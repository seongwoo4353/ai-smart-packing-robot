# 전체 흐름 시험 (e2e): 음성 · CV → DB → 동작 계획 → 동작 제어

> 2026-11-27 · 계획 파트(4kdia). `test_full_flow.py` (ROS 2, 한 프로세스에서 진짜 노드를 같이 띄움)

## 실행
```bash
source /opt/ros/jazzy/setup.bash && source ~/cobot2/ws/install/setup.bash
cd ~/cobot2/ws/src/test/e2e && python3 -m pytest test_full_flow.py -v
```
빌드 필요: `packing_interfaces packing_planner pack_control_sim integration_mock voice_processing`

## 흐름도(`docs/Phase별_흐름도.md` Phase 1)와 대조

초록 = 이 시험에서 진짜 코드로 확인, 노랑 = 가짜 노드로 대신 확인, 빨강 = 코드 없음 (시험 안 함)

```mermaid
flowchart TB
    U["사용자 음성"] -->|마이크| A1
    subgraph L1["① voice_processing"]
        A1["A1 STT"] -->|/stt/text| A2["A2 요청 분석"] --> A3["A3 주문 JSON"]
        A2 --> A7["A7 응답"]
    end
    subgraph L2["② perception"]
        B1["B1 카메라"] --> B2["B2 YOLO"] --> B3["B3 위치 · 크기"] --> B9["B9 잡을 공간"] --> B4["B4 상품 속성"]
    end
    subgraph L3["③ MongoDB · db_server"]
        ONT["온톨로지 크기 · 온도"]
        BOX["상자 정보"]
        RUN[("회차 기록")]
    end
    subgraph L4["④ planner"]
        D1["D1 매칭"] --> D2["D2 온도 구역"] --> D3["D3 층별"] --> D4["D4 3D Bin Packing<br/>가장 작은 상자"] --> D5["D5 유효성 검사"]
    end
    subgraph L5["⑤ 제어"]
        E1["E1 /pack 서버"] --> E0["E0 상자 접기"] --> E2["E2 파지"] --> E3["E3 적재"] --> E4["E4 결과 확인"]
        E4 -.-> X1["X1 재시도 · 중단"]
    end
    A3 -->|/order| D1
    A3 -->|/db/order| RUN
    B4 -->|/perception/objects| D1
    ONT -->|MongoDB · /ontology/dict| D1
    BOX -->|MongoDB · /db/box| D4
    D5 -->|/pack goal| E1
    E4 -->|/pack result| F["포장 완료"]
    F -->|/db/save_run| RUN
    X1 -->|/alert| G2["⑥ UI 알림"]

    classDef ok fill:#16a34a,color:#fff
    classDef mock fill:#eab308,color:#000
    classDef none fill:#dc2626,color:#fff
    class A2,A3,A7,D1,D2,D3,D4,D5,E1,E2,E3,F ok
    class A1,B1,B2,B3,B9,B4,ONT,BOX,RUN mock
    class E0,E4,X1,G2 none
```

| 흐름도 노드 | 지금 코드 | 이 시험 |
|---|---|---|
| A1 STT | `voice_processing` (Whisper API) | 가짜 STT 결과 → `/stt/text` 확인 |
| A2 · A3 요청 분석 · 주문 JSON, A7 응답 | `VoiceOrderNode.converse` (LLM 해석만 가짜) | `/order`, `/response`(start), 수량 확인 |
| B1 ~ B4 인지 | 실제 노드 없음 | `FakePerception` (`/perception/objects`) |
| ③ 온톨로지 · 상자 | MongoDB 읽기(계획) · `mock_db`(`/ontology/dict`, `/db/box`) | 계획이 DB 시드(= MongoDB 내보내기)로 읽음 |
| ③ 회차 기록 | 실제 `db_server` 없음 | `mock_db` JSON: Order · ProductInstance · PackingResult |
| D1 ~ D5 계획 | `packing_planner` | 상자 선택 · 온도 층 · 가장 작은 상자 · 몽쉘 밀어 놓기 |
| E1 ~ E3 제어 | `pack_control_sim` (참고 구현). `robot_control` 에는 `/pack` 서버 없음 | `/pack` 결과 성공 |
| E0 상자 접기 | 없음 (상자는 사람이 놓음, 계획이 `/alert box_selected` 로 안내) | 안 함 |
| E4 결과 확인 · X1 재시도 | `/perception/check` 호출 없음. 재계획은 계획에 있음 (`test_ros_flow.py` 에서 확인) | 안 함 |
| G2 UI 알림 | `ui` 가 `/alert` 표시 | 알림 내용만 확인 |

결정사항 변경으로 흐름도와 달라진 곳: 상자는 UI 선택(G1) 대신 **계획이 가장 작은 상자 자동 선택**(2026-11-27 오후), 물성은 `/ontology/query` 대신 **MongoDB / `/ontology/dict`**.

## 흐름과 쓰는 노드

| 단계 | 노드 | 진짜 / 가짜 | 주고받는 것 |
|---|---|---|---|
| ① 음성 (마이크) | `voice_processing` `VoiceOrderNode` | **진짜 노드**. 마이크 녹음 · STT · LLM 만 가짜 | `/order`, `/db/order`, `/response` |
| ② CV (카메라) | `packing_planner` `FakePerception` | 가짜 (실제 인지 노드 없음). 실제 물건 1개씩, 몽쉘은 세워 둠 | `/perception/objects`, 수량은 `/perception/inventory` |
| ③ DB | `integration_mock` `MockDb` | 가짜 (실제 `db_server` 없음). JSON 파일에 저장 | `/db/order` → Order, `/db/save_instances` → ProductInstance, `/db/save_run` → PackingResult · Order |
| ④ 동작 계획 | `packing_planner` `PlannerNode` | 진짜 | 물품 판단(DB 상품 P00x) → 온도 층 → 가장 작은 상자 자동 선택 · 꽉 채우기 → `/pack` |
| ⑤ 동작 계획 · 제어 | `pack_control_sim` `PackSimServer` | 진짜 (RViz 모드, 로봇 없음) | `/pack` → TCP 경유점 → 실행 → 결과 |

## 확인하는 것

| 시험 | 주문 | 확인 |
|---|---|---|
| `test_full_flow_real_four_items` | 빼빼로 · 오레오 · 몽쉘 · 마이쮸 1개씩 | Order · ProductInstance · PackingResult 저장, 상자 **2-1호**(B003), 몽쉘 **58mm 로 잡고 밀어 놓기**, 온도 층, 더 작은 상자로는 안 됨, 제어 4개 성공 |
| `test_full_flow_cold_items_below_room_items` | 빼빼로(차가움) · 오레오 · 마이쮸 | 상자 **2호**(B002, 1호는 오레오가 안 들어감), 차가운 빼빼로 아래에 상온 물건 없음 |
| `test_full_flow_smallest_box_for_small_items` | 빼빼로 · 마이쮸 | 상자 **1호**(B001) |
| `test_full_flow_unknown_item_stops_with_alert` | 계란 2개 | 음성 노드 수량 확인에서 멈춤, 계획 · 제어로 안 감 |

온도: DB 온톨로지(`data/ontology/packing.ttl`) — P001 빼빼로 · P004 몽쉘 차가움, 나머지 상온. 규칙: 상온 물건 위에 차가운 물건을 놓지 않는다 (차가운 것 아래층).

## 지금 코드에서 빈 곳 (실제 시연 전에 필요)

| 파트 | 빈 곳 | 영향 |
|---|---|---|
| 인지 | `/perception/objects` 를 주는 실제 노드 없음 (YOLO 모델만 있음) | 시험은 가짜 인지. 실제로는 카메라 → 인식 → 선반 좌표(TF) 노드 필요 |
| DB | 실제 `db_server` 없음 (`/db/order` · `/db/save_run` 를 MongoDB 에 쓰는 노드) | 계획은 MongoDB 를 **읽기만** 함. 저장은 `mock_db`(JSON) 로만 확인 |
| 제어 | `robot_control` 에 `/pack` 액션 서버 없음 (동작 라이브러리 · `pick_test` 만) | 시험은 `pack_control_sim`. 실제 로봇은 `pack_control_sim backend:=dsr` 또는 `robot_control` 에 `/pack` 서버 추가 |
| 음성 | OpenAI API · 마이크 필요 | 시험은 STT · LLM 결과를 정해 둠. 실제 발화 · LLM 해석은 따로 확인 |
| 공통 | `box_pose` 가정값 (0.45, −0.30) 이면 2-1호 먼 구석이 도달 밖 | 시험은 (0.30, −0.25) 로 둠. 실측 필요 |
