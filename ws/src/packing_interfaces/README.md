# packing_interfaces (통합 초안)

> 상태: **제안** (통합 2026-11-27, HT 초안 `cobot2_interfaces` → 계획 파트가 `packing_interfaces`에 반영, 2026-11-27).
> 확정되면 `docs/인터페이스.md`에 "확정"으로 표시합니다.

## 빌드 (사람이 직접)
```bash
cd ws && colcon build --packages-select packing_interfaces && source install/setup.bash
ros2 interface show packing_interfaces/action/Pack     # 확인
```

## 통신 이름 ↔ 타입

| 이름 | 방식 | 타입 | 보내는 쪽 → 받는 쪽 | Phase |
|---|---|---|---|---|
| `/perception/objects` | Service | `srv/PerceptionObjects` | 계획 → 인지 | 1 |
| `/perception/check` | Service | `srv/PerceptionCheck` (**새로 추가**) | 제어 → 인지 | 1 (grasp · midway는 3) |
| `/ontology/query` | Service | `srv/OntologyQuery` | 인지 · 계획 · 제어 → DB | 1 |
| `/db/box` | Service | `srv/DbBox` | 계획 → DB | 1 |
| `/db/save_instances` | Service | `srv/SaveInstances` | 계획 → DB | 1 |
| `/db/save_run` | Service | `srv/SaveRun` | 계획 → DB | 1 |
| `/pack` | Action | `action/Pack` | 계획 → 제어 | 1 |
| `/plan/preview` | Topic | `msg/PackingPlan` | 계획 → UI | 2 |
| `/plan/confirm` | Service | `srv/PlanConfirm` | UI → 계획 | 2 |

아직 `std_msgs/String` (JSON)로 두는 것 (Phase 1 임시): `/order`, `/db/order`, `/response`, `/stt/text`, `/voice/command`, `/ui/box_select`, `/perception/inventory`, `/alert`

정의하지 않은 것: `/clear_object` Action (Phase 3)

## 단위 · 좌표 규칙
- 상자 · 물건 크기, 상자 안 배치(`placement_min_corner_mm` 등): **mm**
- `geometry_msgs/Pose` · `PoseStamped` (인식 자세, TCP 목표 자세): ROS 표준대로 **m + 쿼터니언**
  - `docs/인터페이스.md` 공통 규칙("길이 mm")과 다릅니다. 필드 이름에 `_mm`이 없는 Pose는 m으로 봅니다 [제안]
- 좌표계 `frame_id`: 선반 기준 좌표계 `shelf` (Y축 음(-) 방향 사용) [제안]

## 계획 파트 초안에서 바꾼 것 (모두 기존 필드는 그대로 두고 덧붙임)

| 파일 | 바뀐 점 | 이유 |
|---|---|---|
| `msg/BoxSpec.msg` | `size`, `label`, `outer_mm` 추가 | `docs/인터페이스.md` 상자 정보 형식 |
| `srv/DbBox.srv` | 요청에 `size` 추가 (`""` = 전체) | 상자는 UI가 고르므로 고른 상자 하나만 조회 |
| `msg/OrderItem.msg` | `product_id`·`quantity` → `name`·`count`·`product_id` | items 형식 확정(name·count), DB 실제 스키마. 이 msg를 쓰는 코드는 아직 없음 |
| `action/Pack.action` | Result에 `holding_item` 추가 | 제어 파트 제안 (15:00) |
| `srv/PerceptionCheck.srv` | 새로 만듦 | `/perception/check` (인터페이스 표 Phase 1) |
| `CMakeLists.txt`, `package.xml` | 위 srv 등록, 설명 문구 | |

계획 노드(`packing_planner`)가 쓰는 필드는 하나도 지우거나 이름을 바꾸지 않았습니다.

## 계획 파트 변경 (2026-11-27, TCP 자세는 제어가 계산)

| 파일 | 바뀐 점 |
|---|---|
| `msg/PackingItem.msg` | TCP 자세 6개 · `tip_poses` 삭제. `pick_pose`, `place_center_mm`(바닥면 중심), `grip_axis_on_object`, `grip_axis_in_box`, `weight_g`, `tip_axis` 추가 |
| `action/Pack.action` | Result에 `completed_instance_ids`, `failed_stage` 추가, `reason_code`에 `IK_FAILED` · `OUT_OF_REACH` |

자세한 분담과 필드 설명: `ws/src/packing_planner/docs/계획-제어_분담_및_주고받는_데이터.md`
