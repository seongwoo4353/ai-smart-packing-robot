# 동작 계획 ↔ 동작 제어 역할 분담 (안): TCP 자세·손목 회전을 제어가 맡는 경우

> 작성: 2026-11-26 19:07 · 계획 파트 → 제어 파트 공유용
> 상태: **제안 (팀 미확정)**. 지금 코드는 계획이 TCP 자세 6개까지 만듭니다. 이 문서는 "TCP 자세와 손목 회전을 제어가 맡는다"로 정했을 때의 분담안입니다.
> 관련 문서: `동작계획_출력데이터_제어파트_요청.md` (현재 방식 기준 출력 데이터와 `/pack` 결과 요청)

---

## 1. 한 줄 요약

**상자 안 좌표까지는 계획, 로봇 좌표부터는 제어**가 맡습니다.

- 계획은 "무엇을 · 어느 상자에 · 상자 안 어디에 · 어느 방향으로 쥐어서 · 몇 번째로"까지 정합니다.
- 제어는 그걸 받아서 로봇 손끝(TCP)이 지나갈 자세, 손목 각도, 높이, 경로를 계산하고 실행합니다.
- 단, **파지 방향(물건의 어느 변을 쥘지)은 계획이 정하고 제어는 바꾸지 않습니다.** 계획이 손가락 여유 10mm를 그 방향 양옆에만 비워 두고 배치를 짰기 때문입니다.

```
 ┌──────────────────── 계획 (planner) ────────────────────┐   ┌──────────────── 제어 (/pack server) ────────────────┐
 주문·인식·DB → 상자 선택 → 상자 안 배치 → 순서 → 파지 방향    →   TCP 자세 계산 → 역기구학 확인 → 실행 → 결과 보고
                       (상자 좌표계, mm)                     /pack       (선반·로봇 좌표계, m / posx)
 ←────────────────── 부분 재계획 ◀── 실패 결과 (몇 개 성공, 어디서, 왜, 실제 위치) ◀─────────────────────────────┘
```

---

## 2. 담당 구분표

### 2-1. 동작 전

| 할 일 | 지금 | 이 안 | 비고 |
|---|---|---|---|
| 주문 해석, 물건 매칭, 오검출 거르기 | 계획 | 계획 | |
| 크기 측정 (쿼터니언으로 놓인 방향 판단) | 계획 | 계획 | |
| 집을 수 있는지 판정 (파지 폭 + 20 ≤ 110mm) | 계획 | 계획 | 배치 전에 걸러야 상자 선택이 맞음 |
| 상자 선택, 상자 안 위치·회전, 넣는 순서 | 계획 | 계획 | |
| **파지 방향** (물건 길이/폭 중 어느 변, 상자 x/y 중 어느 축) | 계획 | **계획** | 제어는 그대로 따름 |
| 그리퍼 벌림 폭·파지 폭 | 계획 | 계획 | 파지 방향에서 바로 나옴 |
| 도달 거리 대략 검사 (200~800mm) | 계획 | 계획 (유지 권장) | 계산 비용이 거의 없고 상자 먼 구석 문제를 미리 막음 |
| **TCP 자세 6개** (`pre_grasp`~`retreat`) | 계획 | **제어** | 4장 계산식 참고 |
| **손목 yaw** (집을 때·놓을 때) | 계획 | **제어** | RG2 장착 방향 반영 |
| **이동 높이, 파지 깊이, 놓기 높이** | 계획 | **제어** | |
| **상자 좌표 → 선반 좌표 → 로봇 좌표** | 계획(선반까지) + 제어(로봇) | **제어** | 계획은 `box_pose`만 전달 |
| 역기구학·관절 한계·특이점 확인 | 제어 | 제어 | 안 되면 goal 거부 + 이유 보고 |
| 밀어서 눕히기 자세 (기본 off) | 계획 | **제어** | 계획은 "눕힘 여부 + 넘길 축"만 |

### 2-2. 동작 중

| 할 일 | 담당 |
|---|---|
| 경로 방식(`movel`/`movej`), 속도·가속도 | 제어 |
| 그리퍼 열기·닫기, 쥐는 힘, 파지 성공 확인 | 제어 |
| 충돌 감지, 안전 정지, 음성 `stop` 시 정지 | 제어 |
| 진행 상황 보고 (`/pack` feedback) | 제어 |
| 음성 `stop`/`cancel` 시 goal 취소 | 계획 |
| 순서 변경 | **안 함** (계획 순서대로만) |

### 2-3. 동작 후

| 할 일 | 담당 |
|---|---|
| 놓은 직후 실제 위치 측정 | **미정** (제어 손목 카메라 / 인지 요청 / 측정 안 함) |
| 성공·실패 판정, 실패 이유 보고 (`/pack` result) | 제어 |
| 재계획 여부 판단, 부분 재계획, 새 goal | 계획 |
| DB 저장 (PackingResult, Order.items[].product_id) | 계획 |

---

## 3. 기능 개발 목록과 핵심 기술

### 3-1. 계획 파트 (`packing_planner`, 노드 `planner`)

| 기능 | 상태 | 핵심 기술 | 코드 |
|---|---|---|---|
| 주문 JSON 해석, 이름 → product_id, 별칭 | 완료 | 문자열 매칭, 음성 형식 호환 | `order_json.py` |
| YOLO 클래스 → product_id, 크기로 오검출 제외 | 완료 | 측정 크기 vs DB 크기 비교 (40mm) | `perception_map.py` |
| 쿼터니언 크기 측정 | 완료 | 회전 행렬 투영 | `box_selector.measure_from_pose` |
| 상자 선택 + 배치 | 완료 | 3D 빈 패킹: 큰 것부터 + EMS(Lai & Chan 1997, Parreño 2008) → 분기 한정 | `ems_packing.py`, `exact_packing.py` |
| 배치 제약 7개 | 완료 | 간격 6mm, 지지율 70%, 온도 층, 위 적재 금지, 손가락 여유 10mm | `bin_packing.check_placement` |
| 적재 순서 | 완료 | 아래층 → 냉장 먼저 → 큰 것 먼저 | `planner.create_plan` |
| 부분 재계획 | 완료 | 고정 물건을 탐색 시작 상태로 | `planner.replan_remaining` |
| DB 문서·FK 검사 | 완료 | MongoDB 실제 스키마 6개 컬렉션 | `db_schema.py` |
| **출력 메시지 변경 (이 안 채택 시)** | 할 일 | TCP 자세 6개 대신 5장 필드 | `packing_planner_node._to_plan_msg` |
| **TCP 계산 제거 (이 안 채택 시)** | 할 일 | `grasp.py`는 UI 미리 보기용으로만 남김 | `grasp.py`, `validator.py` |

노드 `planner`의 통신:

| 방향 | 이름 | 종류 | 내용 |
|---|---|---|---|
| 받음 | `/order` | Topic | 음성 주문 JSON |
| 받음 | `/voice/command` | Topic | `stop` / `cancel` |
| 받음 | `/ui/box_select` | Topic (latched) | 원하는 상자 |
| 요청 | `/perception/objects` | Service | 물체 위치·쿼터니언·클래스 |
| 요청 | `/ontology/query`, `/db/box` | Service | 물건 속성, 상자 규격 |
| 보냄 | `/plan/preview` | Topic (latched) | 계획 미리 보기 |
| 받음 | `/plan/confirm` | Service | Phase 2부터 사용자 확인 |
| **보냄** | **`/pack`** | **Action goal** | **`PackingPlan` → 제어** |
| 요청 | `/db/save_instances`, `/db/save_run` | Service | DB 저장 |

### 3-2. 제어 파트 (`/pack` Action Server 노드)

| 기능 | 핵심 기술 | 입력 | 출력 |
|---|---|---|---|
| goal 수신·검사 | ROS 2 Action Server (rclpy), goal 거부 처리 | `PackingPlan` | 수락/거부 |
| 좌표 변환 | TF2 (`shelf → base_link`), 상자 좌표 → 선반 좌표 | `box_pose`, `place_center_mm` | 선반 좌표 (m) |
| **TCP 자세 6개 계산** | 4장 계산식, 툴 아래 방향 쿼터니언, ZYZ 오일러(posx) | `pick_pose`, 파지 방향, 놓을 위치·높이 | `posx` 6개 |
| **손목 yaw 계산** | 파지선 방향 + RG2 장착 방향, ±90° 정규화 | 물건 yaw, 파지 방향 | A, B, C 중 C |
| 역기구학 확인 | DSR `ikin` 또는 에뮬레이터 | `posx` | 가능/불가 (+ 어느 자세) |
| 동작 실행 | DSR `movel`, `movej`, 속도·가속도 | `posx` | - |
| 그리퍼 제어 | OnRobot RG2 (폭 mm, 힘 N) | 벌림 폭, 파지 폭 | 실제 폭 (파지 확인) |
| 안전 | DSR 충돌 감지, 음성 `stop` 구독, 정지 | `/voice/command` | 정지 |
| 진행 보고 | Action feedback | - | `current_instance_id`, `completed_items`, `stage` |
| 결과 보고 | Action result | - | 6장 필드 |
| (선택) 놓은 위치 확인 | 손목 카메라 또는 인지 요청 | 놓은 직후 영상 | `placed_actual_*` |

---

## 4. 제어가 맡게 되는 계산식

지금 계획 코드(`grasp.plan_item_motion`)에서 쓰는 식입니다. 제어가 그대로 쓰거나 실기에 맞게 바꾸면 됩니다.

### 4-1. 기호

| 기호 | 뜻 | 받는 곳 |
|---|---|---|
| `h` | 놓인 방향 기준 물건 높이 (mm) | `placed_size_mm.z` |
| `gd` | 파지 깊이 = min(20, 0.6 × h) mm | 제어가 계산 |
| `table_z` | 작업면 높이 (선반 좌표계) | 제어 설정 [확인 필요] |
| `box_pose` | 상자 안쪽 바닥 구석의 선반 좌표 위치·yaw | `PackingPlan.box_pose` |
| `max_h` | 작업대 위 물건 중 가장 높은 것 | 제어가 계산 또는 계획이 전달 |

### 4-2. 높이

```
이동 높이  transit_z = max(table_z + max_h, box_pose.z + 상자 높이) + (h − gd + 80mm)
집기 높이  grasp_z   = table_z + (h − gd)
놓기 높이  place_z   = box_pose.z + 놓을 바닥 z + (h − gd) + 2mm      # 2mm 위에서 열기
```

### 4-3. 위치

```
집기 xy = pick_pose.position (인지 결과 그대로)
놓기 xy = box_pose 위치 + R(box_pose.yaw) · place_center_mm     # place_center = 최소 모서리 + 크기 ÷ 2
```

### 4-4. 손목 yaw

```
물건 yaw (집을 때) = pick_pose 쿼터니언의 z축 회전 (물건 긴 변 방향)
물건 yaw (놓을 때) = box_pose.yaw + yaw_in_box_deg

파지선 yaw = 물건 yaw + (0°  if 긴 변 방향으로 쥠 (grip_axis_on_object = length)
                         90° if 짧은 변 방향으로 쥠 (grip_axis_on_object = width))
TCP yaw    = 파지선 yaw − (90° if RG2 손가락이 TCP y축으로 닫히게 장착 else 0°)
TCP yaw 는 −90°~+90° 로 정규화 (180° 돌려도 손가락은 같은 선이므로)
툴 방향   = 아래 (posx B = 180°)
```

RG2 장착 방향(손가락이 TCP x축/y축 중 어느 쪽으로 닫히는지)은 제어 파트가 실측해서 정해야 합니다 [확인 필요].

### 4-5. 자세 6개와 그리퍼

| 순서 | 자세 | 위치 | 그리퍼 |
|---|---|---|---|
| 0 | - | - | `gripper_open_width_mm`로 벌림 |
| ① | `pre_grasp` | (집기 xy, transit_z), 집기 yaw | 벌림 |
| ② | `grasp` | (집기 xy, grasp_z) | **닫기** → 실제 폭이 `gripper_grip_width_mm` 근처인지 확인 |
| ③ | `lift` | (집기 xy, transit_z) | 쥠 |
| ④ | `pre_place` | (놓기 xy, transit_z), 놓기 yaw | 쥠 |
| ⑤ | `place` | (놓기 xy, place_z) | **열기** |
| ⑥ | `retreat` | (놓기 xy, transit_z) | 벌림 |

### 4-6. 계산 예시 (빼빼로, 2026-11-26 계획 코드 결과)

입력: 빼빼로 160×90×20mm, 작업대 (0.32, −0.45)m, 2호 상자 `box_pose` (0.45, −0.30, 0), 상자 안 최소 모서리 (6, 16, 0)mm, 짧은 변(90mm)으로 쥠

| 값 | 계산 | 결과 |
|---|---|---|
| 파지 깊이 | min(20, 0.6 × 20) | 12mm |
| 집기 높이 | 0 + (20 − 12) | 8mm |
| 이동 높이 | 상자 윗면 150 + (20 − 12 + 80) | 238mm |
| 놓을 중심 (상자) | (6 + 80, 16 + 45) | (86, 61)mm |
| 놓기 높이 | 0 + 0 + (20 − 12) + 2 | 10mm |
| 벌림 폭 / 파지 폭 | 90 + 20 / 90 | 110mm / 90mm |

| 자세 | posx [x, y, z, A, B, C] |
|---|---|
| `pre_grasp` | [320.0, −450.0, 238.0, 0.0, 180.0, 174.3] |
| `grasp` | [320.0, −450.0, 8.0, 0.0, 180.0, 174.3] |
| `pre_place` | [536.0, −239.0, 238.0, 0.0, 180.0, 180.0] |
| `place` | [536.0, −239.0, 10.0, 0.0, 180.0, 180.0] |

제어가 같은 입력으로 계산했을 때 이 값이 나오면 식이 맞게 옮겨진 것입니다. 단 이 값은 선반 좌표계 기준이고 로봇 베이스 보정은 들어 있지 않습니다. 상자 위치와 작업면 높이도 가정값입니다.

---

## 5. 계획 → 제어 메시지 (이 안 채택 시 `PackingItem` 변경안)

| 필드 | 타입 | 뜻 | 지금과 비교 |
|---|---|---|---|
| `sequence`, `instance_id`, `product_id` | | 순번, 물체 ID, 상품 ID | 유지 |
| `pick_pose` | PoseStamped | 인지가 준 물체 중심 위치 + 쿼터니언 (선반 좌표) | **추가** |
| `placement_min_corner_mm` | Point | 상자 안 놓을 위치 (상자 좌표계 최소 모서리) | 유지 |
| `place_center_mm` | Point | 위 값 + 크기 ÷ 2 (편의용) | **추가** |
| `placed_size_mm` | Vector3 | 놓였을 때 크기 x, y, z (z가 높이 `h`) | 유지 |
| `yaw_in_box_deg` | float32 | 상자 안 회전 0° / 90° | 유지 |
| `grip_axis_on_object` | string | `"length"` / `"width"`: 물건의 어느 변을 쥐는지 | **추가** |
| `grip_axis_in_box` | string | `"x"` / `"y"`: 상자 안에서 손가락이 닫히는 방향 | **추가** |
| `gripper_open_width_mm`, `gripper_grip_width_mm` | float32 | 벌림 폭, 파지 폭 | 유지 |
| `weight_g` | float32 | 쥐는 힘 정할 때 참고 | **추가 (선택)** |
| `pre_grasp_pose` ~ `retreat_pose` | PoseStamped × 6 | TCP 자세 | **삭제** |
| `tipped`, `tip_axis` | bool, string | 눕혀서 넣는지, 넘길 축 (기본 off) | `tip_poses` 삭제, 축만 |

`PackingPlan`은 그대로입니다(`box_id`, `box_inner_mm`, `box_pose`, `items[]`, `is_replan`, `fixed_instance_ids` 등).

---

## 6. 제어 → 계획 결과 (`/pack` result)

이 안에서는 역기구학 실패를 제어가 처음 발견하므로, 결과 보고가 더 중요해집니다.

| 필드 | 뜻 | 예시 |
|---|---|---|
| `success` | 다 넣었나 | `false` |
| `completed_count` | 앞에서부터 놓기까지 성공한 개수 | `2` |
| `failed_item_id` | 실패한 물체 | `"INST-1"` |
| `reason_code` | 실패 이유 | 아래 표 |
| `failed_stage` | **어느 자세에서 실패했는지** (이 안에서 추가 제안) | `"pre_place"` |
| `placed_actual_ids`, `placed_actual_min_corner_mm` | 상자 안 실제 위치 (`PLACE_OFFSET`이면 필수) | `["INST-1"]`, `[{x: 24, y: 16, z: 40}]` |

| `reason_code` | 상황 | 계획 처리 |
|---|---|---|
| `IK_FAILED` (추가 제안) | 역기구학 불가, 관절 한계, 특이점 | 그 자리를 빼고 재계획 |
| `OUT_OF_REACH` (추가 제안) | 도달 거리 밖 | 그 자리를 빼고 재계획 |
| `GRASP_FAILED` | 집기 실패, 떨어뜨림 | 재인식 후 다시 집기 |
| `PLACE_OFFSET` | 상자 안에서 틀어짐 | 실제 위치로 고정 후 재계획 |
| `COLLISION` / `TIMEOUT` / `ABORTED` | 충돌, 시간 초과, 중단 | 집기 실패와 같게 |

**goal 전체를 거부할 때** (실행 전 역기구학 검사에서 안 되는 물건이 있을 때)도 `completed_count: 0`, `failed_item_id`, `failed_stage`, `reason_code: IK_FAILED`를 채워 주세요. 그래야 계획이 같은 배치를 다시 보내지 않습니다.

---

## 7. 전체 흐름

```mermaid
sequenceDiagram
    participant V as 음성
    participant P as 계획 (planner)
    participant CV as 인지
    participant DB as DB
    participant C as 제어 (/pack)

    V->>P: /order
    P->>CV: /perception/objects
    CV-->>P: 물체 위치·쿼터니언·클래스
    P->>DB: /ontology/query, /db/box
    Note over P: 상자 선택 · 배치 · 순서 · 파지 방향
    P->>C: /pack goal (상자 좌표 배치 + 파지 방향)
    Note over C: TCP 자세 계산 → 역기구학 확인
    alt 역기구학 불가
        C-->>P: result IK_FAILED + failed_item_id + failed_stage
        Note over P: 그 자리 빼고 재계획
        P->>C: 새 goal
    end
    loop 물건마다
        C->>C: 집기 → 놓기 → (실제 위치 측정)
        C-->>P: feedback
    end
    alt 성공
        C-->>P: result success
        P->>DB: /db/save_run (PackingResult, Order)
    else k번째 실패
        C-->>P: result (completed_count, failed_item_id, reason_code, 실제 위치)
        P->>CV: 재인식
        Note over P: 놓인 물건 고정, 남은 물건만 재계획
        P->>C: 새 goal (남은 물건만)
    end
```

---

## 8. 이 안의 장단점

| 구분 | 내용 |
|---|---|
| 장점 | 이동 높이, 파지 깊이, 경로, 속도를 제어가 실기에 맞춰 바로 고칠 수 있어 튜닝이 빠름 |
| 장점 | 로봇 좌표·보정·RG2 장착 방향을 한 파트가 다 관리해서 좌표 실수가 줄어듦 |
| 단점 | 도달 불가를 제어 단계에서 처음 알게 됨 → 재계획 왕복이 생김 (계획에 거리 검사를 남기면 대부분 막음) |
| 단점 | 파지 방향을 제어가 바꾸면 옆 물건과 충돌. 바꿔야 하면 계획에 재계획 요청 필요 |
| 단점 | 메시지 필드가 바뀌어서 양쪽 코드를 같이 고쳐야 함 |

---

## 9. 제어 파트와 확인할 것

| 번호 | 질문 | 기본안 |
|---|---|---|
| 1 | 이 분담안으로 갈지 | 팀 결정 |
| 2 | RG2 손가락이 TCP x/y 중 어느 축으로 닫히는지 | 실측 [확인 필요] |
| 3 | 작업면 높이 `table_z`, 상자 위치 `box_pose`, 로봇 베이스 위치 | 실측 [확인 필요] |
| 4 | 이동 여유 80mm, 놓기 2mm 위 열기, 파지 깊이 최대 20mm를 그대로 쓸지 | 그대로 시작 |
| 5 | ③→④ 이동을 `movel`/`movej` 중 무엇으로 | 제어 결정 |
| 6 | 쥐는 힘을 무게(`weight_g`)로 정할지 | 제어 결정 |
| 7 | 역기구학 실패 시 goal 전체 거부 / 해당 물건에서 멈춤 | 6장 형식으로 보고 |
| 8 | 놓은 직후 실제 위치를 무엇으로 잴지 | 1차 시연은 측정 안 함 |
| 9 | `failed_stage`, `IK_FAILED`, `OUT_OF_REACH` 추가에 동의하는지 | 추가 제안 |

**한계:** 4장 계산식과 예시는 지금 계획 코드의 가정값(로봇 베이스 = 선반 원점, 작업면 높이 0, 상자 (0.45, −0.30)m) 기준입니다. 실측 후 숫자가 바뀌며, 역기구학 가능 여부는 이 문서의 어떤 식으로도 확인되지 않습니다.
