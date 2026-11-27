# 상품 · 상자 ID MongoDB 기준 맞추기 (변경 요청)

> 2026-11-27 · 계획 파트(4kdia) → 제어 · 통합 · 인지 · DB
> 상태: **요청**. 각 파트가 자기 코드를 고친다. 계획 코드는 PR #24에서 이미 MongoDB 기준.

## 1. 기준 (MongoDB `AI_Smart_Packing_Robot`, DB 파트 `db/seed`)

| 물건 | `product_id` (파트끼리 주고받는 ID) | `product_name` | 실측 (길이 × 너비 × 높이 mm) |
|---|---|---|---|
| 빼빼로 | **`P001`** | `peppero_almond` (DB 15:3x 갱신, YOLO 클래스와 같음) | 164 × 88 × 25 |
| 오레오 | **`P002`** | `OREO_original` | 222 × 52 × 52 |
| 마이쮸 | **`P003`** | `jelly_red` | 126 × 31 × 12 |
| 몽쉘 | **`P004`** | `pie` | 235 × 202 × 58 |

| 상자 | `box_id` | `post_no` | `size` | 안쪽 (mm) |
|---|---|---|---|---|
| 소 | **`B001`** | `1` | `small` | 211 × 180 × 90 |
| 중 | **`B002`** | `2` | `medium` | 260 × 170 × 150 |
| 대 | **`B003`** | `2-1` | `large` | 340 × 245 × 100 |

- `/pack`, `PackingResult`, `Order.items[].product_id`, `PerceptionResult.detections[].product_id`는 위 ID를 쓴다
- 음성 · UI는 그대로 둬도 된다: 한국어 이름(빼빼로 …)과 상자 `"1"` · `"2"` · `"2-1"` / small · medium · large는 계획이 위 ID로 바꿔 쓴다

## 2. 파트별 요청

### 제어 (`ws/src/robot_control`)
| 파일 | 줄 | 지금 | 바꿀 값 |
|---|---|---|---|
| `config/robot.yaml` | 152 | `product_id: OREO_original` | `product_id: P002` |
| `config/robot.yaml` | 158 | `product_id: pepero_almond` | `product_id: P001` (DB product_name 은 이제 `peppero_almond`) |
| `config/robot.yaml` | 164 | `product_id: jelly_red` | `product_id: P003` |
| `config/robot.yaml` | 170 | `product_id: pie` | `product_id: P004` |
| `config/robot.yaml` | 147 주석 | "상품 DB 이름 (develop 6954d57)" | "MongoDB product_id (P001~P004)" |
| `README.md` | 78 | `OREO_original` · `pepero_almond` · … | `P002` · `P001` · `P003`(마이쮸) · `P004`(몽쉘) |
| `test/test_grasp_geometry.py` | 38 | `ItemSpec('pepero', 'pepero_almond', (160.0, 90.0, 20.0), …)` | `ItemSpec('pepero', 'P001', (164.0, 88.0, 25.0), …)` (실측) |
- `/pack` goal의 `box_id`는 `B001` ~ `B003`이 온다
- 크기도 실측으로: 빼빼로 쥐는 폭 88 → 벌림 108 (여유 2mm)

### 통합 (`ws/src/integration_mock`)
| 파일 | 줄 | 지금 | 바꿀 값 |
|---|---|---|---|
| `config/mock_seed.json` | 4 ~ 11 | `pepero_box` · `oreo_box` · `monshell_box` · `mychew`, 이름 한국어, 가정 크기 | 1장 표의 `product_id` · `product_name` · 실측 크기 (`db/seed/Product.json`과 같게) |
| `config/mock_seed.json` | 14 ~ 19 | `box_id` `"1"` · `"2"` · `"2-1"` | `B001` · `B002` · `B003` + `post_no` `"1"` · `"2"` · `"2-1"` |
| `config/mock_seed.json` | 23 ~ 27 | 선반 위 빼빼로 2 · 오레오 1 · 마이쮸 2 | 실제 물건 1개씩, `product_id` P00x |
| `test/test_flow.py` | 19 ~ 22, 38, 43, 55 | 위 이전 값 | 바뀐 시드 값 |
- `test/test_flow.py`의 `test_boxes_match_planner_fallback_config` · `test_planner_reads_dict_into_product_ids`는 계획 시드가 예전 ID(`"1"`, `pepero_almond`)라고 비교함 → 계획 시드는 이제 DB ID(`B001`, `P001`). 시드를 DB 값으로 바꾸면서 기대값도 바꿔 주기 (나머지 11개는 통과)
- **지금 바로 영향**: 계획 노드 기본값이 MongoDB 직접 읽기(`db.source: mongo`)라, `mock_perception`이 보내는 `pepero_box`를 모름 → `mock_all.launch.py`로 시험할 때는 시드를 바꾸기 전까지 계획에 `db.source:=service`를 주면 이전처럼 `mock_db`를 씀

### 인지 (YOLO)
| 지금 클래스 | MongoDB | 요청 |
|---|---|---|
| `peppero_almond` | `peppero_almond` / `P001` | **해결**: DB가 YOLO 철자로 맞춤 |
| `jelly_red` | `jelly_red` / `P003` | 그대로 |
| (오레오 · 몽쉘 미학습) | `OREO_original` / `pie` | 학습 때 DB `product_name`과 같은 클래스 이름 |
- 인식 결과 `product_id`에는 `P001` ~ `P004`를 넣어 주기. 클래스 이름만 와도 계획이 **MongoDB Product 에서 product_id · product_name 을 찾아** 쓴다 (`perception_map.resolve_class`, 철자가 조금 달라도 찾음). DB `PerceptionResult` 저장에는 `product_id` 필요
- 근거: `history/history_인지/train_v2-…zip` 안 `best.pt`의 `names` = `jelly_red`, `peppero_almond`

### DB
- 온톨로지 속성(무게 · 파손)이 MongoDB Product에 없음 → 넣을지, 계획 시드로 둘지
- 상자 ID 공식 표기: 결정사항(`"1"` · `"2"` · `"2-1"`)과 DB(`B00x`) → 통합과 정하기 (계획은 둘 다 받음)

## 3. 공통 확인
- **pie(몽쉘) 실측 235 × 202 × 58은 RG2로 다룰 수 없음** (눕히면 폭 202 > 110, 세우면 높이 202 > 모든 상자). 물건 교체 또는 그리퍼 검토 필요
