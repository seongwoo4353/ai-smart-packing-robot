# [제안] 계획 파트 초안. 확정은 통합 파트가 docs/인터페이스.md 에서 한다.
# 물건 1개를 집어서 놓는 데 필요한 정보.
# 2026-11-27: TCP 자세 · 손목 회전 · 높이 계산은 제어가 맡는다. 계획은 상자 안 배치와 파지 방향까지 보낸다.
uint32 sequence
string instance_id
string product_id
bool is_icepack
# ---- 집기 (선반 좌표계)
geometry_msgs/PoseStamped pick_pose           # 인지가 준 물체 중심 위치 + 쿼터니언 그대로
# ---- 놓기 (상자 좌표계, mm. 원점 = PackingPlan.box_pose)
geometry_msgs/Point placement_min_corner_mm   # 놓일 자리의 최소 모서리
geometry_msgs/Point place_center_mm           # 놓일 자리의 바닥면 중심 (x, y = 최소 모서리 + 크기 ÷ 2, z = 바닥 높이)
geometry_msgs/Vector3 placed_size_mm          # 놓였을 때 크기 x, y, z (z = 높이)
float32 yaw_in_box_deg                        # 상자 안 회전 0 / 90
# ---- 파지 방향 (계획이 정함. 손가락 여유를 이 방향 양옆에만 비워 두었으므로 제어는 바꾸지 않는다)
string grip_axis_on_object                    # "length" | "width": 물건의 어느 변을 쥐는지 (pick_pose 로컬 x = length)
                                              #   tipped=true 면 밀고 난 뒤 다시 잡을 때 기준이고 "height"(원래 높이 축)도 됨
string grip_axis_in_box                       # "x" | "y": 상자 안에서 손가락이 닫히는 방향
float32 gripper_open_width_mm                 # 집으러 내려갈 때 벌림 = DB 쥐는 폭 + 20 (최대 110, 2026-11-28). 그리퍼는 닫고 시작 → 열기 → 쥐기 → 놓기 → 닫기
float32 gripper_release_width_mm              # 상자 안에서 놓을 때 벌림 = 파지 폭 + 20 (최대 110). 옆 물건 · 벽에 손가락이 안 닿게
float32 gripper_grip_width_mm                 # 파지 폭
float32 weight_g                              # 쥐는 힘 참고 (Phase 1 은 0 일 수 있음)
# ==== 세우기 · 밀어 놓기 · 도구 밀기 (2026-11-29 합의): 계획은 필요하면 아래 값을 채워 보내고,
#      제어가 이 값을 보고 세부 동작(자세 · 밀기 거리 · 도구 위치)을 맞춰 움직인다. 아직 못 하는 동작은 UNSUPPORTED 로 돌려줌
# ---- 밀어서 세우기 · 눕히기. 더 작은 상자에 들어갈 때만 세움 (planner tipping.all_faces=false)
#   제어 순서: pick_pose 에서 tip_axis 쪽을 쥐고 멈춤턱으로 옮김 → tip_axis 방향으로 밀어 넘어뜨림
#             → 다시 인식 → grip_axis_on_object 쪽을 쥐고 place_center_mm 에 놓기 (자세 · 밀기 거리는 제어가 계산)
bool tipped
string tip_axis                               # "length" | "width": 넘어진 뒤 위를 향하는 로컬 축 = 미는 축 (tipped=false 면 "")
# ---- 밀어 놓기 (2026-11-27, 예: 몽쉘 235×202×58 — 눕히면 수평 두 변 모두 RG2 로 못 잡음)
#   place_method = "push_down": 가장 얇은 변(placed_size_mm.z)을 쥐고(grip_axis_on_object = "height"),
#   옆으로 세운 채 place 자리의 한쪽 끝에 내려놓은 뒤, 밀어 넘어뜨려 placement 자리에 눕힌다.
#   작업대에서 눕혀 있으면 먼저 세운다 (멈춤턱 밀기). 자세 · 밀기 거리는 제어가 계산
string place_method                           # "" (보통) | "push_down" | "tool_push"
# ---- 도구로 밀어 넣기 (2026-11-27). 손가락 여유를 배치 제약에서 뺐으므로, 놓을 자리 옆에 손가락이 못 들어가면
#   place_method = "tool_push": release_center_mm 에 먼저 내려놓고, 도구(단단한 판 · 자)를 잡아
#   push_axis_in_box 방향(push_dir)으로 push_distance_mm 밀어 place_center_mm 에 맞춘다. 도구 위치 · 미는 높이는 제어
geometry_msgs/Point release_center_mm         # 먼저 내려놓을 자리 바닥면 중심 (상자 좌표계, mm)
string push_axis_in_box                       # "x" | "y"
int8 push_dir                                 # +1 | -1 (place_center = release_center + push_dir × push_distance_mm)
float32 push_distance_mm
# ---- 무게중심 · 그리퍼 위치 (2026-11-28). DB 상품 무게중심(com_x · com_y · com_z)이 있으면 계획이 채운다
#   쥐는 축 방향은 그리퍼가 가운데로 맞추므로 중심, 다른 수평 축은 무게중심 쪽으로 옮긴 점을 쥔다 (손가락이 물건 끝을 넘지 않게)
#   use_grip_point = false 면 이전처럼 pick_pose 중심 · place_center_mm 를 쥔다
bool use_grip_point
geometry_msgs/Vector3 com_offset_mm           # 무게중심 − 물건 중심 (물건 로컬: x = 긴 변, y = 짧은 변, z = 높이, mm)
geometry_msgs/Point grip_point_pick_m         # 집을 때 그리퍼 TCP 수평 위치 (선반 좌표계 m, z = 물체 중심 높이)
geometry_msgs/Point grip_point_place_mm       # 놓을 때 그리퍼 TCP 수평 위치 (상자 좌표계 mm, z = 놓는 바닥 높이)
