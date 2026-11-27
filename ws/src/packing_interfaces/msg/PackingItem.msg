# [제안] 계획 파트 초안. 확정은 통합 파트가 docs/인터페이스.md 에서 한다.
# 물건 1개를 집어서 놓는 데 필요한 정보. Pose = TCP 목표 자세, 선반 기준 좌표계
uint32 sequence
string instance_id
string product_id
bool is_icepack
geometry_msgs/PoseStamped pre_grasp_pose
geometry_msgs/PoseStamped grasp_pose
geometry_msgs/PoseStamped lift_pose
geometry_msgs/PoseStamped pre_place_pose
geometry_msgs/PoseStamped place_pose
geometry_msgs/PoseStamped retreat_pose
float32 gripper_open_width_mm
float32 gripper_grip_width_mm
geometry_msgs/Point placement_min_corner_mm   # 상자 좌표계 기준 (UI 3D 예시도용)
geometry_msgs/Vector3 placed_size_mm
float32 yaw_in_box_deg
# ---- 밀어서 눕히기 (기본 off). tipped=true 면 아래 순서를 먼저 실행한 뒤, 재인식 → 위 6개 자세로 재파지·적재
bool tipped
string[] tip_step_names                       # tip_pre_grasp, tip_grasp, tip_lift, station_pre, station_place,
                                              # station_retreat, push_pre, push_start, push_end, push_retreat
geometry_msgs/PoseStamped[] tip_poses         # tip_step_names 와 같은 순서 (선반 좌표계 TCP 목표)
float32 push_distance_mm
float32 push_height_mm
