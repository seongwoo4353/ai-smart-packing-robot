# planner — ④ 동작 계획 계층

> 2026-11-27: 상자를 `docs/결정사항.md` 실측 내부 치수와 box_id(`1`·`2`·`2-1`)로 바꿨습니다. 아래 결과 표의 `3호`와 수치, `docs/` 문서 3개의 상자 값은 바꾸기 전(1호 220×190×90 · 2호 270×180×150 · 3호 350×250×100) 기준입니다.
> 2026-11-27: TCP 자세 · 손목 회전 · 높이는 제어가 계산합니다. `/pack`의 `PackingItem`은 `pick_pose`, 상자 안 배치, 파지 방향(`grip_axis_*`)만 보냅니다. 아래 TCP 자세 설명은 계획 안 대략 검사 · 미리 보기용입니다.

주문 JSON(`/order`)을 받으면 인지·온톨로지·DB를 조회해 UI에서 고른 상자(소 1호 · 중 2호 · 대 2-1호)를 우선 쓰고, 선택이 없으면 다 들어가는 가장 작은 상자를 고르고, 적재 계획을 만들어 `/pack` Action으로 제어 파트에 넘깁니다. Phase 1 기본 방식은 **크기 기준: 큰 것부터 + 빈 공간 채우기(EMS)로 첫 답 → 분기 한정으로 더 꽉 찬 배치 확인**입니다. 물건 5개 주문은 수십 ms 안에 최적 확인까지 끝나고, EMS만 쓰면 2호가 필요한 주문을 1호에 넣은 사례도 있습니다. 물건 치수는 실측 전 가정값입니다.

## Phase 1 크기 기준 적재 알고리즘 (`planner.mode: exact`, 기본)

| 단계 | 하는 일 | 코드 |
|---|---|---|
| [1] 크기 검출 | CV 물체 검출 후 나오는 쿼터니언으로, 위를 향한 축을 높이로·나머지 중 긴 쪽을 긴 변으로 정함. 치수는 CV가 재면 그 값, 안 재면 DB Product 크기(x=length, y=width, z=height) [확인 필요: 인지 좌표계 축 순서] | `box_selector.measure_from_pose`, `planner.create_plan` |
| [2] 측정 오차 | 물건·벽 간격 6mm, 쌓은 높이 ≤ 상자 높이 − 6mm, 손가락 공간 0 | `bin_packing.PackingConfig`, `check_placement` |
| [3] 빠른 탈락 | 부피 합 초과, 물건 하나라도 상자보다 큼 → 그 상자 건너뜀 | `exact_packing.quick_reject` |
| [4] 첫 답 | 큰 것부터 + EMS 최적 맞춤, 정렬 3 × 고르는 기준 3 = 9번 | `ems_packing.ems_pack_best` |
| [5] 분기 한정 | 물건 × 6방향(가로 · 세로 · 높이 면) × 빈 공간 모서리로 가지를 뻗는다. 비용 = 바닥(가장 낮은 칸) 보이는 비율 + 0.001 × 예상 동작 시간(초), 하한이 최선 이상이면 가지 자름. 손가락 자리 · 도구 밀기 길 · 도달 범위가 안 되는 배치는 답으로 안 받음. 상자당 2초 상한 (2026-11-27 변경, 이전: 감싸는 부피 최소) | `exact_packing.exact_pack` |
| [6] 상자 결정 | 1호 → 2호 → 2-1호(UI · 주문 `box` 먼저), 처음 다 들어가는 상자 = 채움률 최대 | `exact_packing.select_box_exact` |
| [7] 실행 순서·검사 | 아래층부터, 같은 층은 냉동 → 냉장 → 상온 → 부피 큰 것부터. 지지율·겹침·Y−·도달 범위 검사 | `planner.create_plan`, `validator.validate_plan` |

코드 안에도 같은 번호로 `[n단계]` 머리말과 근거를 주석으로 달았습니다.

**적용한 모델링**

| 자료 | 적용 | 위치 |
|---|---|---|
| Parreño 외 (2008) maximal-space 알고리즘, INFORMS JoC 20(3) | 적용 | [4] 빈 공간 관리·최적 맞춤 |
| Lai·Chan (1997), Computers & Industrial Engineering | 적용(개념) | [4] 빈 최대 공간 |
| LAFF / FFD (큰 것부터) | 적용 | [4] 정렬 |
| Crainic·Perboli·Tadei (2008) Extreme Point, INFORMS JoC 20(3) | 부분 적용 | [5] 후보 위치를 모서리로 제한 |
| 3D-ODRPP (감싸는 부피 최소, CP 모델) | 2026-11-27 까지 [5] 목적. 지금은 바닥 덮기 + 동작 시간 | [6] 상자 결정 |
| OR-Tools CP-SAT | 미적용 | 설치 불가로 분기 한정으로 대체. 팀원 PC에서 최적성 증명용으로 추가 가능 |
| py3dbp, packer3d | 미적용 | 비교 기준선 후보 |
| PCT, GOPT, DeepPack3D (강화학습) | 미적용 | 물건 순서를 모르는 온라인 문제용 |

## 물건 4종과 인지 YOLO 연결 (18:25~18:27)

| 물건 | product_id | 크기 (mm, 추정) | 위에서 집기 |
|---|---|---|---|
| 빼빼로 | `pepero_almond` | 160 × 90 × 20 | 가능 (벌림 110 = RG2 최대) |
| 오레오 | `OREO_original` | 220 × 50 × 50 | 가능. 항상 2호 이상 |
| 몽쉘 | `pie` | 230 × 110 × 60 | 눕힌 자세 불가, 옆으로 세우면 가능 |
| 마이쮸 | `jelly_red` | 120 × 30 × 10 | 가능 |

- 인지 파트 YOLOv8n-seg(`train_peppero_v1`)는 클래스 `peppero_almond` 1개입니다. `perception_map.py`가 이 이름을 `pepero_almond`로 바꿉니다.
- 학습 검증에서 배경 오검출이 24건(사람 팔 신뢰도 0.9 등) 나와서, 측정 크기가 DB와 40mm 넘게 다른 검출은 계획에서 뺍니다(`perception.fp_reject_mm`).

## 부분 재계획 (적재 도중 실패)

제어가 `plan.items`를 순서대로 실행하다 실패하면, 계획은 **이미 상자에 놓인 물건을 움직이지 않는 장애물로 두고 남은 물건만** 같은 상자에서 다시 계획합니다(`planner.replan_remaining`). 제어 파트 문서(협동2 적재 순서·배치 알고리즘, 7장)의 흐름을 반영했습니다.

```mermaid
flowchart TD
    A["/pack goal: items 1~5"] --> B["제어: 순서대로 집기·놓기"]
    B -->|전부 성공| OK["완료 → /db/save_run (고정+새 물건 합쳐 저장)"]
    B -->|"k번째 실패"| R["result: completed_count, failed_item_id, reason_code,<br/>placed_actual_ids / _min_corner_mm"]
    R --> C{"상자 안에 물건 있음?"}
    C -->|없음| F["처음부터 재계획 (상자 선택 포함)"]
    C -->|있음| P["재인식 → replan_remaining<br/>고정 물건 = 탐색 시작 상태"]
    P -->|성공| G["새 goal: 남은 물건만 (is_replan, fixed_instance_ids)"]
    G --> B
    P -->|REPLAN_NO_SPACE / NEEDS_POSE| AL["중단 → ⑤ /alert"]
```

| `reason_code` [제안] | 실패한 물건 위치 | 계획 처리 |
|---|---|---|
| `GRASP_FAILED` | 상자 밖 (작업대) | 남은 물건에 포함, 재인식 위치로 다시 집기 |
| `PLACE_OFFSET` | 상자 안, 틀어짐 | 실제 위치(`placed_actual_*`)로 고정 장애물. 위치가 없으면 `REPLAN_NEEDS_POSE` |
| `COLLISION` / `TIMEOUT` / `ABORTED` | 상자 밖으로 봄 | `GRASP_FAILED`와 같음 |

- 상자는 바꾸지 않습니다. 이미 물건이 들어 있기 때문입니다.
- 고정 물건은 EMS 시작 빈 공간에서 빠지고(`ems_packing.initial_spaces`), 분기 한정의 시작 배치가 됩니다(`exact_pack(..., fixed=)`). 제약 검사·순서 정렬·최종 검사도 모두 고정 물건을 포함합니다.
- 제어가 실제 위치를 주면 그 위치로 고정합니다. 계획과 6mm 넘게 다르면 경고를 남깁니다.
- 재계획을 또 재계획해도 고정 물건이 누적됩니다(`fixed_items`). 횟수는 `retry_max`로 제한합니다.
- 실험 결과: 물건 5개 중 2개를 놓은 뒤 3번째 집기에 실패한 경우, 남은 3개 재계획에 2ms가 걸렸습니다. 첫 번째 물건이 가운데로 50mm 밀리면 `REPLAN_NO_SPACE`가 납니다.

## 음성 파트 연동 (cobot2 PR #7 `voice_order_node`)

| 토픽 | 방향 | 형식 | planner 처리 |
|---|---|---|---|
| `/order` | 구독 | `{"order_id","raw_text","order_status":"ok","mode":"simple"\|"group","items":[{"name","count"}],"conditions","question","box"}` | `parse_order` → `resolve_order` → 계획 |
| `/voice/command` | 구독 | `"stop"` / `"cancel"` | 진행 중 주문 중단, `/pack` goal 취소 (`ORDER_CANCELLED`) |
| `/ui/box_select` | 구독 (latched) | `"small"`/`"medium"`/`"large"` | 선호 상자 |

- `order_id`는 음성 노드가 `YYYY-MM-DD_HHMMSS_xxxxxx` 형식으로 붙입니다. 비어 있으면 planner가 `ORD-…`로 만듭니다.
- `items: []`는 선반 위 물건 전부, `box: null`은 자동 선택입니다.
- 물건은 4종(빼빼로·오레오·몽쉘·마이쮸, 18:25 결정)입니다. 음성 파트 기본 물건 목록(`계란`, `우유`)을 이 4종으로 바꿔 달라고 요청해야 합니다 [요청].
- 음성 파트 테스트 문장 37개(`test/data/voice_phase1_orders.jsonl`)를 planner 입력으로 그대로 돌려 봅니다.

## 그리퍼 여유 (17:28 팀 결정)

| 항목 | 값 | 적용 위치 |
|---|---|---|
| 그리퍼 여유 가로폭 | 20mm (벌림 폭 = 파지 폭 + 20) | `gripper.open_margin_mm` |
| 손가락 여유 | 파지 방향 양옆 각각 10mm | `gripper.finger_clearance_mm` |

- RG2 최대 110mm라 집을 수 있는 물건 폭은 90mm 이하입니다. 빼빼로(90mm)는 딱 맞고, 몽쉘(눕혀서 110mm)은 `GRIP_WIDTH_EXCEEDED`입니다. 몽쉘을 옆으로 세워 두면(짧은 변 60mm) 집을 수 있습니다.
- 파지 폭 검사는 쿼터니언으로 잰 '지금 놓인 방향' 기준입니다.

## UI 상자 선택 (`/ui/box_select`)

UI(`ros2 run ui web_ui --port 8080`)에서 고른 상자를 planner가 latched(TRANSIENT_LOCAL)로 구독합니다. planner가 나중에 떠도 마지막 선택을 받습니다.

- 받는 값: `small`·`medium`·`large`(UI가 보내는 값), `소`·`중`·`대`, `1호`·`2호`·`2-1호`, box_id `1`·`2`·`2-1`, `{"box": ...}` JSON. `""`·`auto`는 자동 선택.
- 음성 JSON `box`와 다르면 `ui_box.priority`(기본 `ui`)를 따르고 경고를 남깁니다.
- 고른 상자는 선호값입니다. 물건이 안 들어가면 더 큰 상자로 바꾸고 경고합니다.

## 밀어서 눕히기 (`tipping.enabled`, 기본 false)

기본값은 세운 그대로 z축 회전 0°/90°만 허용합니다. `tipping.enabled: true`로 켜면, 네모난 상자형이면서 위 적재 금지가 아닌 물건(취급주의·귀중품·원통·구·비정형 제외)에 한해 6방향을 허용합니다. 그리고 **눕혔을 때 상자가 더 작아질 때만** 밀기 동작을 붙입니다. 상자가 같으면 세운 채로 넣습니다.

| 순서 | 자세 이름 (`PackingItem.tip_step_names`) | 내용 |
|---|---|---|
| T1 | `tip_pre_grasp`, `tip_grasp`, `tip_lift` | 처음 위치에서 위로 집기 |
| T2 | `station_pre`, `station_place`, `station_retreat` | 밀기 스테이션에 세워 놓기. 앞 아래 모서리를 멈춤턱에 붙임 |
| T3 | `push_pre`, `push_start`, `push_end`, `push_retreat` | 그리퍼를 닫고 뒤쪽 윗부분(높이 × 0.8)을 수평으로 밀기 |
| T4 | `pre_grasp`, `grasp`, `lift` | (제어) 재인식 후 넘어진 물건을 위에서 다시 잡기 |
| T5 | `pre_place`, `place`, `retreat` | 상자에 넣기 |

- 미는 거리 = 미는 높이 × 폭 ÷ √(폭² + 높이²) + 15mm. 무게중심이 앞 아래 모서리를 넘을 때까지 밉니다.
- 멈춤턱 없이 마찰만으로 넘기려면 마찰계수 > 폭 ÷ (2 × 미는 높이)여야 합니다. 그래서 멈춤턱을 두는 것을 기본으로 했습니다.
- 넘어진 뒤 위치는 예측값입니다. 제어 파트는 T3 뒤에 반드시 `/perception/objects`로 다시 인식해야 합니다.
- 예시: 150×70×100mm 상자는 세운 채로는 2호, 밀어서 눕히면(높이 70) 1호에 들어갑니다. 대신 61mm를 미는 동작과 재파지가 추가됩니다.
- 스테이션 위치(`tipping.station`)와 멈춤턱 높이는 설치 후 실측값으로 바꿔야 합니다 [확인 필요].

**한계:** 분기 한정의 최적은 "후보 위치(빈 공간 모서리) 범위 안에서"입니다. 연속 좌표 전체의 최적을 증명하지는 않습니다. 물건이 5개를 넘거나 상자당 2초를 넘기면 그때까지의 최선을 쓰고 `시간 상한 도달`로 표시합니다.

## 주문 JSON (2026-11-26 16:44 형식)

```json
{"order_id": null, "order_status": "ok", "items": [{"name": "빼빼로", "count": 2}],
 "mode": "simple", "raw_text": "빼빼로 두 개 포장해 줘", "box": "large"}
```

| 필드 | 계획에서의 처리 |
|---|---|
| `order_id` | null 이면 `ORD-YYYYMMDD-HHMMSS` 생성 |
| `order_status` | `ok` 가 아니면 계획하지 않음 (`ORDER_NOT_READY`) |
| `items[].name` | 작업대에서 인식된 상품의 `product_name`과 비교. 일치 → 포함("마이쮸" ⊂ "마이쮸 포도") 순. 후보가 여럿이면 `ORDER_AMBIGUOUS` |
| `items[].count` | 수량. 인식된 개수가 모자라면 `ORDER_MISMATCH` |
| `items` 비어 있음 | 인식된 물건 전부 (최대 5개) |
| `mode` | `simple` = 그냥 적재 / `same_kind` = 같은 물체끼리 |
| `box` | 원하는 상자. `small·medium·large` → box_id `1·2·2-1`. 그 상자에 다 들어가면 그대로, 아니면 다른 상자 + 경고 |

이전 형식(`run_id`, `status`, `items[{product_id, quantity}]`)도 그대로 받습니다.

## DB 저장 (MongoDB 실제 스키마, 19:02 반영)

DB 파트가 Atlas에서 확인한 필드만 씁니다. 스키마에 없는 값(측정 크기, 그리퍼 폭 등)은 DB에 쓰지 않습니다.

| 시점 | 서비스 | 컬렉션 | 계획이 쓰는 문서 |
|---|---|---|---|
| 인식 직후 | `/db/save_instances` | ProductInstance | `{instance_id, product_id, perception_result_id, instance_pose{position{x,y,z}, orientation{x,y,z,w}, frame_id}}` |
| 완료 시 | `/db/save_run` | PackingResult | `{packing_result_id, order_id, box_id, packing_status, placements[{instance_id, position{x,y,z}, rotation{x,y,z}}]}` |
| 완료 시 | `/db/save_run` (`order_json`) | Order | `items[].product_id`를 이름 매칭으로 채운 Order 문서 (음성 노드가 먼저 저장한 문서 갱신용) [제안] |

- `placements` 순서 = 적재 순서. `position`은 상자 좌표계 최소 모서리(mm), `rotation`은 배치 회전(deg)입니다. 세운 그대로면 `(0, 0, yaw)`입니다 [확인 필요: DB 파트와 표기 규칙].
- `packing_status`: `planned` / `running` / `completed` / `failed` [제안]. DB 예시 값은 `completed`입니다.
- FK는 MongoDB가 강제하지 않으므로, 저장 전에 `db_schema.check_references()`로 `box_id`, `placements[].instance_id`, `Order.items[].product_id`가 실제로 있는지 검사합니다. 하나라도 없으면 저장하지 않습니다.
- 크기 단위는 DB 문서에 없습니다. 계획은 mm로 씁니다 [확인 필요].

## [4단계] 상세: 큰 것부터 + EMS (`planner.mode: ems`로 단독 사용 가능)

1. **정렬:** 부피가 큰 물건부터 넣습니다. 위에 아무것도 올리면 안 되는 물건(취급주의·귀중품·윗면 비평탄, Phase 2~3)은 맨 뒤에 둡니다.
2. **빈 공간 목록(EMS):** 처음에는 상자 내부 전체(벽 간격 3mm 안쪽) 하나입니다.
3. **자리 찾기:** 물건마다 모든 "빈 공간 × 회전 0°/90° × 파지 방향" 조합을 봅니다. 물건 + 손가락 공간(기본 0mm) + 측정 오차 간격(6mm)이 들어가는 곳 중 실제 제약(지지율 70%, 위 적재 금지, 냉장품 상온 위 금지, 겹침)을 통과하는 곳만 남기고, 아래 기준으로 고릅니다.
   - 가장 낮은 곳 (바닥부터 채움)
   - 남는 여유가 가장 작은 곳 (최적 맞춤 → 빈틈 최소)
   - 안쪽 모서리
4. **공간 쪼개기:** 놓은 물건과 겹치는 빈 공간을 최대 6조각(왼·오른·앞·뒤·아래·위)으로 쪼갭니다. 다른 공간 안에 완전히 들어가는 공간과, 남은 물건 중 가장 작은 것도 못 들어가는 공간은 버립니다.
5. **여러 번 시도:** 정렬 기준(부피 / 바닥 면적 / 높이) × 고르는 기준(최적 맞춤 / 긴 변 정렬 / 안쪽 모서리) 9가지를 모두 돌립니다. 그중 전부 넣었고 이용률이 높고 높이가 낮은 결과를 씁니다.
6. **상자:** 주문의 `box`를 먼저, 그다음 작은 상자(부피)부터 시도해 처음 다 들어가는 상자로 정합니다.
7. **실행 순서:** 아래층부터, 같은 층에서는 냉동 → 냉장 → 상온, 그다음 부피 큰 것부터 (`/pack` goal의 `items` 순서).

검증 결과:
- 손가락 공간과 간격을 0으로 두면 같은 상자 4개·8개, 섞인 상자 3개(200×80 + 120×80 + 80×80)를 200×160 바닥에 이용률 100%, 남은 공간 0으로 채웁니다.
- 실제 설정(측정 오차 간격 6mm)에서는 물건 사이에 6mm씩 틈이 남습니다. 남은 빈 공간은 `free_spaces`(위치·크기)로 보고하므로 UI에 표시할 수 있습니다.

참고 문헌 (알고리즘 계열):
- Parreño 외, A maximal-space algorithm for the container loading problem, INFORMS Journal on Computing 20(3), 2008
- Crainic·Perboli·Tadei, Extreme point-based heuristics for three-dimensional bin packing, INFORMS Journal on Computing 20(3), 2008
- Lai·Chan, Developing a simulated annealing algorithm for the cutting stock problem, Computers & Industrial Engineering, 1997

**한계:** 3D 상자 채우기는 NP-hard라서 빈 공간 0을 보장하는 빠른 방법은 없습니다. EMS는 그리디(한 번 놓은 물건은 다시 옮기지 않음)라서 최적해를 놓칠 수 있고, 그래서 9가지 순서로 돌린 뒤 실패하면 3D 탐색(`bin_packing.pack_items`)으로 한 번 더 찾습니다.

> 근거: `docs/Phase별 흐름도`(2026-11-26), MongoDB ERD(2026-11-26), 팀원 지시(16:12 규칙 1~5, 16:19 상자 자동 선택·온도 층). 통신 이름과 메시지는 모두 [제안]이고 통합 파트가 `docs/인터페이스.md`에서 확정합니다.

## 흐름도 대응 (D1 ~ D11)

| 노드 | 파일 | 내용 | Phase |
|---|---|---|---|
| D1 매칭 | `ontology.match_order`, `order_json.py` | 음성 JSON `items`가 비면 인식된 물건 전부(최대 5개). 수량 부족이면 `ORDER_MISMATCH` | 1 |
| D2 우선순위 | `box_selector.stacking_order`, `planner.loading_priority` | 냉동 → 냉장 → 상온, 같은 물체끼리(`mode`), 바닥 면적 큰 것 먼저 | 1 |
| D6 무게 층 배치 | 위 + 점수 | 무거운 것 먼저·아래 | 2 |
| D7 형태별 점유 | `bin_packing` | 원통 78.5%, 육각기둥 86.6% 지지 면적, 구·눕힌 원통 굴림 방지 | 2 |
| D8 파손·귀중품 | `bin_packing` | 위 적재 금지, 귀중품 벽 회피 | 3 |
| D3 층별 계획 (선택) | `box_selector.select_box` | 팀 규칙 2~4 (`planner.mode: rule`일 때, 아래 분석) | 1 |
| D4 3D Bin Packing | `exact_packing.py` (기본), `ems_packing.py`, `bin_packing.pack_items` (보조) | EMS 첫 답 + 분기 한정. 실패하면 3D 탐색 | 1 |
| D11 아이스팩 | `planner.py` | 냉장·냉동품이 있으면 아이스팩 포함 | 3 |
| D5 유효성 검사 | `validator.py` | 지지율, 손가락 여유, 위 적재 금지, 온도 층, Y− 규칙, 도달 범위 | 1 |

Phase는 `config/planner.yaml`의 `phase`로 정하고, 아직 안 쓰는 온톨로지 속성은 기본값으로 둡니다. 예를 들어 Phase 1에서는 무게·형태·귀중품을 무시합니다.

## 통신 (흐름도 표의 이름 그대로)

| 이름 | 방식 | 방향 | 인터페이스 |
|---|---|---|---|
| `/order` | Topic | ① → ④ | `std_msgs/String` (음성 JSON) |
| `/perception/objects` | Service | ④ → ② | `PerceptionObjects.srv` → `SceneObject[]` (instance_id, perception_result_id, product_id, class_name, confidence, pose, dimensions_m) |
| `/ontology/query` | Service | ④ → ③ | `OntologyQuery.srv` → `ProductInfo[]` (MongoDB width·length·height + 온톨로지 무게·귀중품·파손·온도) |
| `/db/box` | Service | ④ → ③ | `DbBox.srv` → `BoxSpec[]` (box_id, box_name, width, length, height) |
| `/plan/preview` | Topic | ④ → ⑥ | `PackingPlan` (Phase 2~ 미리 보기, Phase 1은 로그용) |
| `/plan/confirm` | Service | ⑥ → ④ | `PlanConfirm.srv` (Phase 2~: 확인해야 `/pack` 전송) |
| `/pack` | Action | ④ → ⑤ | `Pack.action` goal: `PackingPlan` |
| `/db/save_run` | Service | ④ → ③ | `SaveRun.srv` (PackingResult 문서 + Order 문서) |
| `/db/save_instances` | Service | ④ → ③ | `SaveInstances.srv` (ProductInstance 문서 배열) |

`/ui/box_select`는 쓰지 않습니다. 상자는 자동으로 고르고(16:19), 원하는 상자는 주문 JSON의 `box`로 받습니다(16:44). 흐름도·결정사항의 "UI에서 소·중·대 선택(0·1·2호)"과 다르므로 공통 파트 확정이 필요합니다.

## MongoDB 실제 스키마 대응 (Atlas, 2026-11-26 19:02)

| 컬렉션 | 업무 ID [UK] | 계획에서 읽기 | 계획에서 쓰기 |
|---|---|---|---|
| Order | `order_id` | 음성 `/order` JSON (`order_status, mode, items[{name, count}], conditions, raw_text`) | `items[].product_id` 채운 문서 (`order_json`) |
| Product | `product_id` | `product_name, width, length, height` | - |
| Box | `box_id` | `box_name, width, length, height` (내부 1호 211×180×90, 2호 260×170×150, 2-1호 340×245×100) | - |
| PerceptionResult | `perception_result_id` | `detections[{product_id, class_name, confidence, pose}]` (SceneObject로 받음) | - (인지 파트가 씀) |
| ProductInstance | `instance_id` | - | `product_id, perception_result_id, instance_pose` |
| PackingResult | `packing_result_id` | - | `order_id, box_id, packing_status, placements[{instance_id, position, rotation}]` |
| 온톨로지 (MongoDB 밖) | - | 무게, 귀중품 여부, 파손 위험, 온도 (`config/ontology_seed.json`) + 제안: 형태, 파지 폭 | - |

FK 관계: `Order.items[].product_id → Product`, `PerceptionResult.order_id → Order`, `detections[].product_id → Product`, `ProductInstance.product_id → Product`, `ProductInstance.perception_result_id → PerceptionResult`, `PackingResult.order_id / box_id → Order / Box`, `placements[].instance_id → ProductInstance`.

## 온도 층 규칙

냉장·냉동품은 아래층, 상온품은 위층에 둡니다. 냉장·냉동품을 상온 물건 위에 올리는 배치는 하드 제약으로 막고, 냉장품끼리는 서로 붙도록 점수를 줍니다(냉장품 같은 구역).

> 근거(팀원 제공 자료): 「국내 식품냉동창고 온도분포 실태 및 확률분포모델 분석」, 한국식품위생안전성학회지, 2019. 대형 냉동창고의 상·중·하단 온도를 조사한 결과, 냉기가 아래로 가라앉아 자연대류·강제대류 방식 모두 하단 온도가 가장 낮았습니다. 이 결과를 소형 택배 상자에 그대로 적용할 수 있는지는 검증하지 않았습니다 [확인 필요].

## 규칙 2~4 분석 (가정 치수 기준, `planner.mode: rule`)

같은 주문을 규칙 모드(3D 탐색 대체 없이)와 3D 탐색으로 각각 계획한 결과입니다.

| 주문 | 규칙 2~4 결과 | 3D 탐색 결과 |
|---|---|---|
| 사진 재현 (큰 상자 1 + 작은 상자 2) | 2호, 3층, 높이 127mm | 2호, 높이 127mm |
| 빼빼로 1 + 오레오 3 (현재 그리퍼 여유) | 3호 | **2호** (최적 증명, 1ms) |
| 냉장 2 + 상온 2 | 실패 (2층 지지율 8%·67%) | 3호, 1층, 높이 40mm |

**규칙 2 (작은 상자부터)**
- 세 상자의 치수가 한 방향으로 커지지 않습니다. 2호는 1호보다 좁고(짧은 변 170 < 180), 2-1호는 2호보다 낮습니다(높이 100 < 150).
- 그래서 짧은 변이 165mm인 물건은 1호에는 들어가는데 2호에는 안 들어갑니다. 높이 120mm인 물건은 2호에는 들어가는데 2-1호에는 안 들어갑니다.
- "작은 상자"의 기준을 부피(1호 3.4L < 2호 6.6L < 2-1호 8.3L)로 정했고, 상자마다 바닥·높이를 따로 검사합니다.

**규칙 3 (바닥 → 높이)**
- 바닥 검사는 물건 하나하나가 바닥에 들어가는지만 봅니다. 물건들의 바닥 면적 합은 보지 않습니다.
- 그래서 바닥 검사를 통과해도 높이 결과는 규칙 4가 층을 몇 개 만드느냐에 달려 있습니다.

**규칙 4 (긴 면 + 짧은 면 > 상자 긴 면 → 2층)**
- 상자 긴 면 한 방향으로만 줄을 세웁니다. 상자 짧은 면 쪽으로 남는 공간은 쓰지 않습니다. 그래서 물건 하나가 한 층을 차지하는 경우가 많고, 위 표에서는 3~5층이 나왔습니다. 1호·2-1호는 높이가 9~10cm라 대부분 높이에서 탈락합니다.
- "다음 물건의 짧은 면을 상자 긴 면 방향으로" 놓으려면 그 물건의 긴 면이 상자 짧은 면에 들어가야 합니다. 오레오(가정 200mm)는 1호(190)·2호(180)에서 이 조건을 못 맞춰 다시 긴 면 방향으로 놓이고, 결국 2층으로 넘어갑니다.
- 층 높이가 고르지 않습니다. 1층에 높이 40mm 물건과 30mm 물건이 섞이면 2층 물건은 40mm 물건 위에만 받쳐집니다. 지지율이 8%·67%로 기준 70%에 못 미쳐 실패한 원인이 이것입니다.
- RG2 손가락 공간(물건 양쪽 12mm씩)을 고려하지 않습니다. 사진처럼 작은 상자 두 개를 딱 붙여 놓는 배치는 위에서 집는 RG2로는 만들 수 없습니다. "옆줄 먼저" 변형에 손가락 공간을 넣으면 사진의 2층 구성(작은 상자 2개 나란히)이 2호 폭 180mm에 들어가지 않습니다.

**구현 방식**
- 규칙 4는 팀원 지시 그대로 기본값(`overflow: layer`)으로 두었습니다.
- 사진처럼 같은 층에 옆줄을 먼저 채우는 변형은 `overflow: row_then_layer`로 고를 수 있습니다.
- 규칙 배치가 유효성 검사에 걸리면 3D 탐색으로 다시 계획하고(`fallback_search: true`), 상자별 탈락 이유를 `box_traces`로 남깁니다. UI 미리 보기에서 그대로 보여줄 수 있습니다.

## 실행

```bash
cd ws/src/packing_planner
python3 -m packing_planner.planner     # 주문 JSON("빼빼로 두 개", large) 데모
python3 -m pytest test/ -q             # 130개 테스트, ROS 불필요

cd ws && colcon build --packages-select packing_interfaces packing_planner && source install/setup.bash
ros2 launch packing_planner planner.launch.py
ros2 topic pub --once /order std_msgs/String \
  "{data: '{\"order_id\": null, \"order_status\": \"ok\", \"items\": [{\"name\": \"빼빼로\", \"count\": 2}], \"mode\": \"simple\", \"raw_text\": \"빼빼로 두 개 포장해 줘\", \"box\": \"large\"}'}"
```

DART Platform·RG2와의 연결은 ⑤ 제어 파트가 맡습니다. `PackingItem`의 6개 자세(선반 좌표계 쿼터니언)는 `transforms.pose_to_posx()`로 DSR `posx`(mm, ZYZ deg)로 바꿀 수 있고, RG2 열림·파지 폭은 `gripper_open_width_mm`, `gripper_grip_width_mm`로 보냅니다.

## 한계

- 이 환경에는 ROS가 없어서 노드는 문법 검사만 했습니다. 모든 서비스·Action을 가짜 노드로 띄운 통합 테스트가 필요합니다.
- 몽쉘 12봉입 상자는 가정 폭 175mm가 RG2 최대 110mm를 넘어서 집을 수 없습니다(`GRIP_WIDTH_EXCEEDED`). 사진의 1층 상자를 로봇으로 넣으려면 실측과 파지 방식 확인이 필요합니다.
- 도달 범위는 구 형태 근사입니다. 최종 확인은 DART 에뮬레이터에서 해야 합니다.
