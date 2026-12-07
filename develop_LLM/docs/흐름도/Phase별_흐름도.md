# Phase별 개발 흐름도

> 근거: `docs/흐름도/초기_흐름도.md`, `docs/설계/결정사항.md` (DB는 MySQL이 아니라 **MongoDB**)
> 상태: Phase 구분과 기능 배정은 HOTEASIK 안(2026-11-26). 세부 완료 기준은 **제안**이다.
> **이 문서는 로드맵(앞으로 무엇을 만들지)이다.** 지금 코드에 무엇이 있는지는 `docs/규약/패키지별_기능.md`, 통신 이름 · 형식의 정본은 `docs/규약/인터페이스.md` 를 따른다. 둘이 이 문서와 다르면 그쪽이 맞다.
> 그림의 통신 이름은 2026-11-29 코드 기준으로 맞췄다 (`/response` Topic, `/ontology/dict`, 상자 자동 선택). 상자 ID 는 `B001`(1호 · 소) · `B002`(2호 · 중) · `B003`(2-1호 · 대).
> 방식: **Phase 1 = 초기 흐름도 계층(① ~ ⑤) 그대로** + ⑥ UI. Phase 2부터는 **이전 그림에 노드를 추가**한다.

## 그림 읽는 법

- **큰 상자(계층) 하나 = ROS 2 노드(패키지) 하나.** 계층 안의 화살표는 같은 노드 안 함수 호출이라 라벨이 없다.
- **계층 사이 화살표**에는 통신 방식과 이름을 적었다. (Topic / Service / Action)
- **③ DB** 안에 **온톨로지**를 하위 그룹으로 묶었다. 온톨로지 안은 다시 **물품 속성**과 **포장 규칙**으로 나뉜다. 상자 정보와 회차 기록은 온톨로지 밖, DB 안에 둔다.
- 화살표가 **그룹(온톨로지 · 물품 속성 · 포장 규칙)에서 시작**하면 "그 그룹을 조회한다"는 뜻이다. 어떤 항목을 어디서 쓰는지는 아래 "온톨로지 항목 → 쓰는 곳" 표를 본다.
- 색: **파랑 = 그 Phase에서 새로 추가된 노드** (Phase 1은 초기 흐름도에 없던 노드), 회색 = 이전 Phase에 있던 노드, 연두 바탕 = 온톨로지 그룹.

## 한눈에 보기

| Phase | 온톨로지 속성       | 물체 형태                      | 적재 · 요청 기능                            | 함께 들어가는 기능                                                                     |
| ----- | ------------- | -------------------------- | ------------------------------------- | ------------------------------------------------------------------------------ |
| 1     | 크기, 온도        | 네모난 상자형                    | 그냥 적재, 같은 물체끼리 모으기, 상자 접기             | 상자 자동 선택(소 · 중 · 대, UI 표시), 잡을 수 있는 공간 탐색, 응답(TTS + UI), 예외 처리 기초, MongoDB 회차별 기록 |
| 2     | + 무게, 형태      | + 고정 형태 (원통형, 육각기둥, 단지 모양) | 무거운 것을 아래로, 특정 물품만 지정                 | 적재 계획 미리 보기(흐름도 + 3D) · 진행 화면 (UI)                                             |
| 3     | + 귀중품, 파손 위험  | + 비정형                      | 특정 물품 빼기, 물건 찾기 (온톨로지로 판단해 치우고 다시 인식) | 아이스팩 배치, 파지 위치 확인 · 작업 중간 이미지 확인                                               |
| 4     | (+ 귀중품 포장 규칙) |                            | 귀중품 포장                                |                                                                                |
| 학습 트랙 |               |                            |                                       | YOLO-seg 학습, LLM 멀티에이전트 · 파인튜닝 (Phase 1부터 병행)                                  |

```mermaid
flowchart LR
    P1["Phase 1<br/>크기 · 온도 · 상자형<br/>그냥 적재 · 같은 물체끼리 · 상자 접기<br/>상자 선택 UI · 응답 · 기록"] --> P2["Phase 2<br/>+ 무게 · 형태<br/>무거운 것 아래 · 특정 물품만<br/>미리 보기 · 진행 화면"] --> P3["Phase 3<br/>+ 귀중품 · 파손 · 비정형<br/>물품 빼기 · 물건 찾기<br/>아이스팩 · 중간 확인"] --> P4["Phase 4<br/>귀중품 포장"]
    TR["학습 트랙<br/>YOLO-seg · LLM 파인튜닝"] -.-> P1
    TR -.-> P2
    TR -.-> P3
    TR -.-> P4
```

## 상자 규격 (소 · 중 · 대)

| 크기 (box_id) | 우체국 박스 | 외경 가로 × 세로 × 높이 (cm) | 내부 실측 (mm) | 비고 |
|---|---|---|---|---|
| 소 (`B001`) | 1호 | 22 × 19 × 9 | 211 × 180 × 90 | |
| 중 (`B002`) | 2호 | 27 × 18 × 15 | 260 × 170 × 150 | |
| 대 (`B003`) | 2-1호 | 35 × 25 × 10 | 340 × 245 × 100 | 외경은 우체국 규격값 (실측 확인 필요) |

- 내부 크기는 실측값이다 (골판지 두께 3mm, `data/box/실측_data`). Bin Packing에는 내부 크기를 쓴다. (갱신: 2026-11-26 공통)
- 소(1호)는 높이 9cm, 대(2-1호)는 10cm라 2층 이상 쌓기 어렵다. 층별 적재(무거운 것 아래)는 중(2호, 높이 15cm)에서 주로 확인한다.
- 대(2-1호)는 바닥 면적이 가장 넓어 물건을 한 층에 많이 놓을 수 있다.

## 계층 → ROS 2 패키지

그림의 계층 ①~⑥ 이 실제로 어느 패키지인지만 적는다. **구현 상태 · 실행 파일 · 파일 목록은 `docs/규약/패키지별_기능.md`** 에서 본다.

| 계층 | 패키지 | 파트 |
|---|---|---|
| ① 사용자 요청 및 AI 처리 | `voice_processing` | 음성·LLM |
| ② 상황 인지 | `perception` (카메라 드라이버는 RealSense 노드) | 인지 |
| ③ DB (온톨로지 · 상자 · 회차 기록) | `db_server` | DB·온톨로지 |
| ④ 동작 계획 | `packing_planner` (실행 파일 `planner`, 확인 팝업 `confirm_popup`) | 계획 |
| ⑤ 동작 제어 | `robot_control` (`/pack` Action Server `pack_server`) | 제어 |
| ⑥ UI | `ui` (`web_ui`) | UI |

그림에는 없지만 함께 도는 패키지: `packing_interfaces`(공용 msg/srv/action), `manual_control`(정지 · 취소 · 홈 · 교시 실행), `system_check`(시작 전 점검), `cobot2_bringup`(통합 launch), 시험용 `integration_mock` · `pack_control_sim`.

## 노드 사이 통신 (Phase별)

결정사항 3장(Topic: 계속 흐르는 데이터 / Service: 요청 → 응답 / Action: 적재처럼 오래 걸리는 작업)을 기준으로 한다.
아래 표는 **각 통신이 어느 Phase 기능에 필요한지**만 적는다. 메시지 형식 · 필드는 `docs/규약/인터페이스.md` 가 정본이다.

| 이름 | 방식 | 보내는 쪽 → 받는 쪽 | 내용 | Phase |
|---|---|---|---|---|
| 음성 · 마이크 | 장치 입력 | 마이크 → ① | 오디오 (노드가 직접 녹음) | 1 |
| `/voice/order` | **Service** (Trigger) | ⑥ → ① | 음성 주문 시작 버튼 | 1 |
| `/stt/text` | **Topic** | ① → ⑥ | STT 문장 | 1 |
| `/order` | **Topic** | ① → ④ (⑥ 도 표시) | 주문 JSON | 1 |
| `/response` | **Topic** | ① → ⑥ | 응답 ("작업을 시작할게요", 되묻기) | 1 |
| `/voice/command` | **Topic** | ① · ⑥ → `manual_control` · ④ | 정지 · 취소 · 홈 · 교시 | 1 |
| `/camera/camera/color · depth` | **Topic** | 카메라 → ② | 영상 · 깊이 | 1 |
| `/perception/objects` | **Service** | ④ → ② (요청) | 인식 결과 (종류 · 좌표 · 크기 · 형태 · 파지 가능 영역 · 속성) | 1 |
| `/perception/inventory` | **Topic** | ② → ① | 작업대 위 물건 수량 (수량 확인용) | 1 |
| `/perception/check` | **Service** | ⑤ → ② | 적재 결과 · 파지 위치 · 중간 이미지 · 귀중품 포장 확인 판정 | 1 (P3부터 파지 · 중간) |
| `/ontology/dict` | **Service** | ④ → ③ 온톨로지 | 물성 딕셔너리 JSON (물품 속성 · 포장 규칙) | 1 |
| `/db/box` | **Service** | ④ → ③ 상자 정보 | 상자 목록 (작은 것부터) → 계획이 가장 작은 상자를 자동 선택 | 1 |
| `/db/order` | **Topic** | ① → ③ | 주문 기록 (Order) | 1 |
| `/db/save_instances` | **Service** | ④ → ③ | 인식 측정값 (ProductInstance) | 1 |
| `/pack` | **Action** | ④ → ⑤ | goal: 적재 계획 + 상자 (물건 하나씩) / feedback: 진행 / result: 성공 · 실패 | 1 (feedback → ⑥은 P2) |
| `/alert` | **Topic** | ④ · `manual_control` → ⑥ | 예외 알림 (재시도 실패 · 중단), 고른 상자 (`box_selected`) | 1 |
| `/db/save_run` | **Service** | ④ → ③ 회차 기록 | 회차별 결과 · 좌표 · 로그 저장 | 1 |
| `/system/health` · `/system/confirm` | **Topic** | `system_check` ↔ ⑥ | 시작 전 자동 점검 · 사람 확인 | 1 |
| `/plan/preview` | **Topic** | ④ → ⑥ · 확인 팝업 | 적재 계획 (흐름도 + 3D 예시도용 데이터) | 2 |
| `/plan/confirm` | **Service** | ⑥ · 확인 팝업 → ④ | 사용자 확인 · 취소 | 2 |
| `/clear_object` | **Action** | ④ → ⑤ | 물건 치우기 | 3 |

- 예전 제안에서 바뀐 것: `/response` Service → **Topic**, `/ontology/query` → **`/ontology/dict`** (`/ontology/query` 는 예비 경로로만 남음), `/ui/box_select`(UI에서 상자 고르기) → **계획이 자동 선택하고 `/alert box_selected` 로 알림** (결정 2026-11-27).
- `/plan/preview` · `/plan/confirm` 은 Phase 2 기능이지만 Phase 1 시험 중에 먼저 만들었다.
- 로봇 구동(파지 · 적재 · 상자 접기 · 치우기 · 아이스팩 · 완충재)은 ⑤ 안에서 Doosan ROS 2 드라이버(Service), RG2 그리퍼(Modbus TCP)를 부른다.

## 온톨로지 항목 → 쓰는 곳

| 그룹 | 항목 | Phase | 쓰는 곳 |
|---|---|---|---|
| 물품 속성 | 크기 | 1 | ② 상품 속성 확인, ④ Bin Packing |
| 물품 속성 | 온도 (상온 · 냉장 · 냉동) | 1 | ④ 온도별 구역, ④ 아이스팩 배치(P3) |
| 물품 속성 | 무게 | 2 | ④ 무게 기반 층 배치, 유효성 검사(하중 · 무게중심) |
| 물품 속성 | 형태 · 파지 방식 | 2 | ② 형태 분류, ⑤ 형태별 파지 전략 |
| 물품 속성 | 귀중품 · 파손 위험 | 3 | ④ 파손 · 귀중품 배치, ④ 치우기 계획, ⑤ 그립 힘 제한 |
| 포장 규칙 | 같은 물체끼리 모으기 | 1 | ④ 적재 우선순위 |
| 포장 규칙 | 냉장품 같은 구역 | 1 | ④ 적재 우선순위 |
| 포장 규칙 | 무거운 것 아래 | 2 | ④ 무게 기반 층 배치 |
| 포장 규칙 | 치우기 규칙 (치워도 되는 물건 · 임시 위치) | 3 | ④ 치우기 계획 |
| 포장 규칙 | 아이스팩 규칙 (냉장품 옆) | 3 | ④ 아이스팩 배치 |
| 포장 규칙 | 귀중품 포장 규칙 (완충재 · 위치) | 4 | ④ 귀중품 포장 계획 |

## 모델 학습 트랙 (Phase 1부터 병행)

학습은 데이터 수집 · 라벨링 · 학습에 시간이 오래 걸리므로, **뒤 Phase에서 쓸 형태까지 Phase 1에서 미리 데이터를 모으고 학습을 시작**한다.

| 모델 | 파트 | Phase 1 | Phase 2 | Phase 3 | Phase 4 |
|---|---|---|---|---|---|
| 객체 인식 (YOLO-seg) | 인지 | 상자형 물건 **1차 학습**. 원통 · 육각기둥 · 단지 · 비정형 물건 · **아이스팩** **데이터 수집 시작** | 고정 형태 클래스 추가 학습, 형태 분류 | 비정형 · 아이스팩 학습 (세그멘테이션 마스크 품질 중요), 가려진 물체 데이터 | 귀중품 클래스 · 시연 환경 최종 학습 |
| LLM 멀티에이전트 · 파인튜닝 | 음성·LLM | 주문 문장 → JSON 데이터셋 수집 시작, 방식 결정 (API / 로컬 LoRA), 하네스 기초 | "~만 넣어 줘" 데이터 추가, **1차 파인튜닝**, 멀티에이전트 구성 | "~는 빼 줘", 물건 찾기 요청 데이터 추가 | 귀중품 포장 요청 데이터, 최종 모델 |

> **선행 조건**: 각 Phase에서 쓸 **실제 물건 목록**이 정해져야 데이터를 모을 수 있다. (`결정사항.md` 미정 1번)

---

## Phase 1: 크기 · 온도, 네모난 상자형 물건

**범위**
- 온톨로지: 물품 속성 **크기 · 온도**, 포장 규칙 **같은 물체끼리 · 냉장품 같은 구역**
- 물체: 네모난 상자형만
- 적재 기능: **그냥 적재**(순서 규칙 없이 들어가는 대로), **같은 물체끼리 모이게**, **상자 접기**(계획이 고른 상자)
- 함께 들어가는 기능: 상자 자동 선택(소 1호 · 중 2호 · 대 2-1호 중 들어가는 가장 작은 것), 잡을 수 있는 공간 탐색, 응답, 예외 처리 기초(재시도 N회 → 중단 · 알림), MongoDB 회차별 기록
- 초기 흐름도에 없던 노드: A7 응답, B9 잡을 수 있는 공간, E0 상자 접기, X1 예외 처리, RUN 회차 기록, ⑥ UI(G1, G2)

| 파트 | 할 일 |
|---|---|
| 음성·LLM | "헬로 로키" 호출(기존 `hello_rokey` 모델) → STT → 주문 JSON, `mode`, 수량 확인, 정지 · 취소 명령 인식, 응답 TTS(구조) + UI (✅ 기초 구현), 대화 흐름(`docs/흐름도/대화흐름.md`), 학습 트랙(데이터셋 · 하네스) |
| 인지 | 상자형 물건 인식, 위치 · 가로 · 세로 측정, 잡을 수 있는 공간 탐색, 결과 확인 판정, 학습 트랙 |
| DB·온톨로지 | MongoDB: 온톨로지(물품 속성 크기 · 온도, 포장 규칙), 상자 정보(1 · 2 · 2-1호 내부 실측), 회차 기록 저장 |
| 계획 | 매칭 → 우선순위(같은 물체 묶기 · 온도별 구역) → 층별 계획 → 상자 자동 선택 + 3D Bin Packing(직육면체) → 유효성 검사 |
| 제어 | 상자 접기, Action Server, 파지 · 적재, 재시도 N회 · 중단 |
| UI | 사용할 상자 표시(소 · 중 · 대), 응답 · 예외 알림 표시 |

```mermaid
flowchart TB
    U["사용자 음성 요청<br/>예: 우유 2개랑 두부 1개 같은 것끼리 넣어 줘"]

    subgraph L1["① 사용자 요청 및 AI 처리 · voice_processing"]
        A1["STT<br/>Whisper"]
        A2["요청 분석<br/>상품명 · 수량 · 조건<br/>적재 방식: 그냥 / 같은 물체끼리"]
        A3["주문 데이터 생성<br/>JSON"]
        A7["응답 생성<br/>작업을 시작할게요"]
        A1 -->|"Topic<br/>/stt/text"| A2
        A2 --> A3
        A2 --> A7
    end

    subgraph L2["② 상황 인지 계층 · perception"]
        B1["카메라"]
        B2["YOLO<br/>상자형 물건 인식 · 분류"]
        B3["OpenCV<br/>위치 · 가로 · 세로 측정"]
        B9["잡을 수 있는 공간 탐색<br/>RG2 폭 · 손가락 여유"]
        B4["상품 속성 확인"]
        B1 -->|"Topic<br/>/camera/color · depth"| B2
        B2 --> B3 --> B9 --> B4
    end

    subgraph L3["③ 데이터베이스 · MongoDB · db_server"]
        subgraph ONT["온톨로지"]
            subgraph ATTR["물품 속성"]
                O1["크기 · 온도"]
            end
            subgraph RULE["포장 규칙"]
                R1["같은 물체끼리 모으기"]
                R2["냉장품 같은 구역"]
            end
        end
        BOX["상자 정보<br/>소 1호 · 중 2호 · 대 2-1호<br/>내부 크기"]
        RUN[("회차 기록<br/>이미지 · 좌표 · 로그")]
    end

    subgraph L4["④ 동작 계획 계층 · packing_planner"]
        D1["주문 상품과 실제 물품 매칭"]
        D2["적재 우선순위 결정<br/>같은 물체 묶기 · 온도별 구역"]
        D3["층별 적재 계획<br/>아래층 → 위층"]
        D4["3D Bin Packing<br/>직육면체 · Extreme Point + EMS"]
        D5["배치 유효성 검사<br/>충돌 · 지지면 · 로봇 접근성"]
        D1 --> D2 --> D3 --> D4 --> D5
    end

    subgraph L5["⑤ 동작 제어 계층 · robot_control"]
        E1["ROS 2 Action Server"]
        E0["상자 접기<br/>선택한 상자"]
        E2["상품 파지<br/>M0609 + RG2"]
        E3["계획된 위치에 적재"]
        E4["카메라로 적재 결과 확인"]
        X1["예외 처리<br/>재시도 N회 → 중단"]
        E1 --> E0 --> E2 --> E3 --> E4
        E4 -. "N회 실패" .-> X1
    end

    subgraph L6["⑥ UI · ui"]
        G1["사용할 상자 표시<br/>소 · 중 · 대 (계획이 자동 선택)"]
        G2["응답 · 예외 알림 표시"]
    end

    F["포장 완료"]

    U -->|"음성<br/>마이크"| A1
    A3 -->|"Topic<br/>/order"| D1
    A7 -->|"Topic<br/>/response"| G2
    B4 -->|"Service<br/>/perception/objects"| D1
    ATTR -->|"Service<br/>/ontology/dict"| B4
    RULE -->|"Service<br/>/ontology/dict"| D2
    D4 -->|"Topic<br/>/alert box_selected"| G1
    BOX -->|"Service<br/>/db/box"| D4
    D5 -->|"Action goal<br/>/pack"| E1
    E3 -.->|"Service<br/>/perception/check"| L2
    E4 -->|"Action result<br/>/pack"| F
    F -->|"Service<br/>/db/save_run"| RUN
    E4 -. "Action result 실패<br/>→ 재인식 · 재계획" .-> D1
    X1 -->|"Topic<br/>/alert"| G2

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    class A7,B9,E0,X1,RUN,G1,G2 new
    style ONT fill:#ecfdf5,stroke:#059669
```

**완료 기준 (제안)**
- 음성으로 요청하면 계획이 고른 상자(소 · 중 · 대)와 응답이 UI에 표시된다.
- 고른 상자를 접은 뒤, 상자형 물건 2종 이상을 "그냥 적재"와 "같은 물체끼리" 두 방식 모두로 넣는다.
- 냉장품은 같은 구역에 모인다.
- 결과 확인에 N회 실패하면 멈추고 알린다.
- 회차 기록(이미지 · 좌표 · 로그)이 MongoDB에 남는다.

---

## Phase 2: + 무게 · 형태, 고정 형태 물체, 미리 보기 UI

**추가 범위**
- 온톨로지: 물품 속성 **무게 · 형태(파지 방식)**, 포장 규칙 **무거운 것 아래**
- 물체: **원통형, 육각기둥, 단지 모양** (형태가 변하지 않는 물체)
- 기능: **무거운 것을 아래로**, **특정 물품만 지정해서 적재** ("우유만 넣어 줘")
- UI: **적재 계획 미리 보기**(흐름도 + 3D 예시도) → 사용자 확인 후 시작, **진행 화면**

| 파트 | 추가할 노드 |
|---|---|
| 음성·LLM | A4 특정 물품 지정 추출 (주문 JSON에 `only` 같은 필드, 형식은 계획 파트와 협의) |
| 인지 | B5 형태 분류 (상자 · 원통 · 육각기둥 · 단지), B6 형태별 크기 · 자세 측정 (지름 · 높이 · 세움/누움) |
| DB·온톨로지 | 물품 속성 O2 무게 · O3 형태, 포장 규칙 R3 무거운 것 아래 |
| 계획 | D6 무게 기반 층 배치, D7 형태별 점유 공간 (원통 → 외접 직육면체 등) |
| 제어 | E5 형태별 파지 전략 (원통 옆면, 단지 목 · 몸통) |
| UI | G3 적재 계획 미리 보기 · 확인, G4 진행 화면 |

```mermaid
flowchart TB
    U["사용자 음성 요청<br/>예: 우유만 넣어 줘, 무거운 건 아래로"]

    subgraph L1["① 사용자 요청 및 AI 처리 · voice_processing"]
        A1["STT"]
        A2["요청 분석<br/>상품명 · 수량 · 조건 · 적재 방식"]
        A4["특정 물품 지정 추출<br/>~만 넣어 줘"]
        A3["주문 데이터 생성<br/>JSON"]
        A7["응답 생성"]
        A1 -->|"Topic<br/>/stt/text"| A2
        A2 --> A4 --> A3
        A2 --> A7
    end

    subgraph L2["② 상황 인지 계층 · perception"]
        B1["카메라"]
        B2["YOLO 인식 · 분류"]
        B5["형태 분류<br/>상자 · 원통 · 육각기둥 · 단지"]
        B3["OpenCV 위치 · 가로 · 세로"]
        B6["형태별 크기 · 자세 측정<br/>지름 · 높이 · 세움/누움"]
        B9["잡을 수 있는 공간 탐색"]
        B4["상품 속성 확인"]
        B1 -->|"Topic<br/>/camera/color · depth"| B2
        B2 --> B5 --> B3 --> B6 --> B9 --> B4
    end

    subgraph L3["③ 데이터베이스 · MongoDB · db_server"]
        subgraph ONT["온톨로지"]
            subgraph ATTR["물품 속성"]
                O1["크기 · 온도"]
                O2["무게"]
                O3["형태 · 파지 방식"]
            end
            subgraph RULE["포장 규칙"]
                R1["같은 물체끼리 모으기"]
                R2["냉장품 같은 구역"]
                R3["무거운 것 아래"]
            end
        end
        BOX["상자 정보<br/>소 1호 · 중 2호 · 대 2-1호"]
        RUN[("회차 기록")]
    end

    subgraph L4["④ 동작 계획 계층 · packing_planner"]
        D1["주문 상품과 실제 물품 매칭<br/>지정 물품만"]
        D2["적재 우선순위<br/>같은 물체 · 온도"]
        D6["무게 기반 층 배치<br/>무거운 것 아래"]
        D3["층별 적재 계획"]
        D7["형태별 점유 공간 계산"]
        D4["3D Bin Packing"]
        D5["배치 유효성 검사<br/>+ 무게중심 · 하중"]
        D1 --> D2 --> D6 --> D3 --> D7 --> D4 --> D5
    end

    subgraph L5["⑤ 동작 제어 계층 · robot_control"]
        E1["ROS 2 Action Server"]
        E0["상자 접기"]
        E5["형태별 파지 전략<br/>원통 옆면 · 단지 목"]
        E2["상품 파지"]
        E3["계획된 위치에 적재"]
        E4["카메라로 결과 확인"]
        X1["예외 처리<br/>재시도 N회 → 중단"]
        E1 --> E0 --> E5 --> E2 --> E3 --> E4
        E4 -. "N회 실패" .-> X1
    end

    subgraph L6["⑥ UI · ui"]
        G1["사용할 상자 표시"]
        G3["적재 계획 미리 보기<br/>흐름도 + 3D 예시도"]
        G4["진행 화면"]
        G2["응답 · 예외 알림"]
    end

    F["포장 완료"]

    U -->|"음성<br/>마이크"| A1
    A3 -->|"Topic<br/>/order"| D1
    A7 -->|"Topic<br/>/response"| G2
    B4 -->|"Service<br/>/perception/objects"| D1
    ATTR -->|"Service<br/>/ontology/dict"| B4
    ATTR -->|"Service<br/>/ontology/dict"| E5
    RULE -->|"Service<br/>/ontology/dict"| D2
    RULE -->|"Service<br/>/ontology/dict"| D6
    D4 -->|"Topic<br/>/alert box_selected"| G1
    BOX -->|"Service<br/>/db/box"| D4
    D5 -->|"Topic<br/>/plan/preview"| G3
    G3 -->|"Service<br/>/plan/confirm"| D5
    D5 -->|"확인 후 Action goal<br/>/pack"| E1
    E1 -->|"Action feedback<br/>/pack"| G4
    E3 -.->|"Service<br/>/perception/check"| L2
    E4 -->|"Action result<br/>/pack"| F
    F -->|"Service<br/>/db/save_run"| RUN
    E4 -. "Action result 실패<br/>→ 재인식 · 재계획" .-> D1
    X1 -->|"Topic<br/>/alert"| G2

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef old fill:#e5e7eb,color:#111,stroke:#9ca3af
    class A4,B5,B6,O2,O3,R3,D6,D7,E5,G3,G4 new
    class U,A1,A2,A3,A7,B1,B2,B3,B9,B4,O1,R1,R2,BOX,RUN,D1,D2,D3,D4,D5,E1,E0,E2,E3,E4,X1,G1,G2,F old
    style ONT fill:#ecfdf5,stroke:#059669
```

**완료 기준 (제안)**
- 상자형과 원통 · 육각기둥 · 단지 물건이 섞인 주문에서 무거운 물건이 아래층에 놓인다. (중 2호 상자)
- "~만 넣어 줘"라고 하면 지정한 물품만 적재된다.
- 작업 전에 미리 보기(흐름도 + 3D)가 뜨고, 확인을 눌러야 시작한다. 진행 화면에 현재 단계가 표시된다.

---

## Phase 3: + 귀중품 · 파손 위험, 비정형, 물품 빼기 · 물건 찾기, 아이스팩, 중간 확인

**추가 범위**
- 온톨로지: 물품 속성 **귀중품 · 파손 위험**, 포장 규칙 **치우기 규칙 · 아이스팩 규칙**
- 물체: **비정형** (모양이 일정하지 않거나 변하는 물체, **아이스팩 포함**)
- 기능
  - **특정 물품은 빼 줘**
  - **물건 찾기**: 찾는 물건이 보이지 않으면, 온톨로지로 가리고 있는 물건을 치워도 되는지(파손 · 귀중품 여부, 치우기 규칙) 판단한다. 치워도 되면 옮기고 **객체 인식을 다시** 한다.
  - **아이스팩 배치**: 냉장 · 냉동 물건 옆
  - **파지 위치 확인**, **작업 중간 이미지 확인** (물건 하나 놓을 때마다)

| 파트 | 추가할 노드 |
|---|---|
| 음성·LLM | A5 제외 물품 추출 ("~는 빼 줘", `exclude` 필드) |
| 인지 | B7 비정형 물체 인식 (세그멘테이션 마스크 · 아이스팩), B8 대상 물건 미발견 판단 |
| DB·온톨로지 | 물품 속성 O4 귀중품 · 파손 위험, 포장 규칙 R4 치우기 규칙 · R5 아이스팩 규칙 |
| 계획 | D8 파손 · 귀중품 배치 (위쪽 · 위에 쌓지 않기), D9 치우기 계획, D11 아이스팩 배치 계획 |
| 제어 | E6 물건 치우기, E7 그립 힘 제한, E11 파지 위치 확인, E12 중간 이미지 확인, E10 아이스팩 파지 · 배치 |

```mermaid
flowchart TB
    U["사용자 음성 요청<br/>예: 계란은 빼고 다 넣어 줘"]

    subgraph L1["① 사용자 요청 및 AI 처리 · voice_processing"]
        A1["STT"]
        A2["요청 분석"]
        A4["특정 물품 지정 추출"]
        A5["제외 물품 추출<br/>~는 빼 줘"]
        A3["주문 데이터 생성<br/>JSON"]
        A7["응답 생성"]
        A1 -->|"Topic<br/>/stt/text"| A2
        A2 --> A4 --> A5 --> A3
        A2 --> A7
    end

    subgraph L2["② 상황 인지 계층 · perception"]
        B1["카메라"]
        B2["YOLO 인식 · 분류"]
        B7["비정형 물체 인식<br/>세그멘테이션 마스크 · 아이스팩"]
        B5["형태 분류"]
        B3["OpenCV 위치 · 크기"]
        B6["형태별 크기 · 자세"]
        B9["잡을 수 있는 공간 탐색"]
        B4["상품 속성 확인"]
        B8{"찾는 물건이<br/>보이나?"}
        B1 -->|"Topic<br/>/camera/color · depth"| B2
        B2 --> B7 --> B5 --> B3 --> B6 --> B9 --> B4 --> B8
    end

    subgraph L3["③ 데이터베이스 · MongoDB · db_server"]
        subgraph ONT["온톨로지"]
            subgraph ATTR["물품 속성"]
                O1["크기 · 온도"]
                O2["무게"]
                O3["형태 · 파지 방식"]
                O4["귀중품 · 파손 위험"]
            end
            subgraph RULE["포장 규칙"]
                R1["같은 물체끼리 모으기"]
                R2["냉장품 같은 구역"]
                R3["무거운 것 아래"]
                R4["치우기 규칙<br/>치워도 되는 물건 · 임시 위치"]
                R5["아이스팩 규칙<br/>냉장품 옆"]
            end
        end
        BOX["상자 정보<br/>소 1호 · 중 2호 · 대 2-1호"]
        RUN[("회차 기록")]
    end

    subgraph L4["④ 동작 계획 계층 · packing_planner"]
        D9["치우기 계획<br/>가리는 물건 선택 · 옮길 위치"]
        D1["주문 상품과 실제 물품 매칭<br/>지정 · 제외 반영"]
        D2["적재 우선순위"]
        D6["무게 기반 층 배치"]
        D8["파손 · 귀중품 배치<br/>위쪽 · 위에 쌓지 않기"]
        D3["층별 적재 계획"]
        D7["형태별 점유 공간<br/>+ 비정형"]
        D4["3D Bin Packing"]
        D11["아이스팩 배치 계획"]
        D5["배치 유효성 검사"]
        D1 --> D2 --> D6 --> D8 --> D3 --> D7 --> D4 --> D11 --> D5
    end

    subgraph L5["⑤ 동작 제어 계층 · robot_control"]
        E1["ROS 2 Action Server"]
        E6["물건 치우기"]
        E0["상자 접기"]
        E5["형태별 파지 전략"]
        E7["그립 힘 제한<br/>파손 위험 물건"]
        E2["상품 파지"]
        E11["파지 위치 확인"]
        E3["계획된 위치에 적재"]
        E12["중간 이미지 확인<br/>물건마다"]
        E10["아이스팩 파지 · 배치"]
        E4["카메라로 최종 결과 확인"]
        X1["예외 처리<br/>재시도 N회 → 중단"]
        E1 --> E0 --> E5 --> E7 --> E2 --> E11 --> E3 --> E12
        E12 -->|"다음 물건"| E5
        E12 -->|"물건 다 놓음"| E10 --> E4
        E11 -. "N회 실패" .-> X1
        E12 -. "N회 실패" .-> X1
    end

    subgraph L6["⑥ UI · ui"]
        G1["사용할 상자 표시"]
        G3["적재 계획 미리 보기"]
        G4["진행 화면<br/>+ 중간 이미지"]
        G2["응답 · 예외 알림"]
    end

    F["포장 완료"]

    U -->|"음성<br/>마이크"| A1
    A3 -->|"Topic<br/>/order"| D1
    A7 -->|"Topic<br/>/response"| G2
    B8 -->|"보임 · Service<br/>/perception/objects"| D1
    B8 -->|"안 보임 · Service<br/>/perception/objects"| D9
    ATTR -->|"Service<br/>/ontology/dict"| B4
    ATTR -->|"Service<br/>/ontology/dict"| E5
    ATTR -->|"Service<br/>/ontology/dict"| E7
    ONT -->|"Service<br/>/ontology/dict"| D9
    RULE -->|"Service<br/>/ontology/dict"| D2
    RULE -->|"Service<br/>/ontology/dict"| D6
    ONT -->|"Service<br/>/ontology/dict"| D8
    RULE -->|"Service<br/>/ontology/dict"| D11
    D9 -->|"Action goal<br/>/clear_object"| E6
    E6 -. "Action result → 객체 인식 다시<br/>Service /perception/objects" .-> B1
    D4 -->|"Topic<br/>/alert box_selected"| G1
    BOX -->|"Service<br/>/db/box"| D4
    D5 -->|"Topic<br/>/plan/preview"| G3
    G3 -->|"Service<br/>/plan/confirm"| D5
    D5 -->|"확인 후 Action goal<br/>/pack"| E1
    E1 -->|"Action feedback<br/>/pack · 중간 이미지"| G4
    E11 -.->|"Service<br/>/perception/check"| L2
    E12 -.->|"Service<br/>/perception/check"| L2
    E11 -. "파지 실패 → 재인식" .-> B1
    E12 -. "적재 오차 → 재계획" .-> D1
    E4 -->|"Action result<br/>/pack"| F
    F -->|"Service<br/>/db/save_run"| RUN
    E4 -. "Action result 실패<br/>→ 재인식 · 재계획" .-> D1
    X1 -->|"Topic<br/>/alert"| G2

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef old fill:#e5e7eb,color:#111,stroke:#9ca3af
    class A5,B7,B8,O4,R4,R5,D8,D9,D11,E6,E7,E11,E12,E10 new
    class U,A1,A2,A4,A3,A7,B1,B2,B5,B3,B6,B9,B4,O1,O2,O3,R1,R2,R3,BOX,RUN,D1,D2,D6,D3,D7,D4,D5,E1,E0,E5,E2,E3,E4,X1,G1,G3,G4,G2,F old
    style ONT fill:#ecfdf5,stroke:#059669
```

**완료 기준 (제안)**
- "~는 빼 줘"라고 하면 그 물품이 제외된다.
- 찾는 물건이 가려져 있으면, 치워도 되는 물건을 옮긴 뒤 다시 인식해서 찾는다.
- 냉장품이 있으면 아이스팩이 그 옆에 놓인다.
- 물건마다 파지 위치 · 중간 이미지를 확인하고, 실패하면 재인식 · 재계획한다. N회 실패하면 멈추고 알린다.
- 파손 위험 물건 0건 파손, 비정형 물체가 포함돼도 적재된다.

---

## Phase 4: 귀중품 포장

**추가 범위**: Phase 3의 귀중품 속성을 이용해 **귀중품 전용 포장 절차**를 추가한다.
세부 방식(완충재 종류, 상자 안 위치, 별도 포장 여부)은 **미정**이다.

| 파트 | 추가할 노드 |
|---|---|
| 음성·LLM | A6 귀중품 포장 요청 인식 ("이건 귀중품이니까 조심히") |
| DB·온톨로지 | 포장 규칙 R6 귀중품 포장 규칙 (완충재 · 위치 · 기록 항목) |
| 계획 | D10 귀중품 포장 계획 (완충재 위치, 상자 중앙 · 상단 배치) |
| 제어 | E8 완충재 배치 |
| 인지 · 제어 | E9 귀중품 포장 확인 이미지 (회차 기록에 저장) |

```mermaid
flowchart TB
    U["사용자 음성 요청<br/>예: 시계는 귀중품이니까 조심히 포장해 줘"]

    subgraph L1["① 사용자 요청 및 AI 처리 · voice_processing"]
        A1["STT"]
        A2["요청 분석"]
        A4["특정 물품 지정"]
        A5["제외 물품"]
        A6["귀중품 포장 요청 인식"]
        A3["주문 데이터 생성<br/>JSON"]
        A7["응답 생성"]
        A1 -->|"Topic<br/>/stt/text"| A2
        A2 --> A4 --> A5 --> A6 --> A3
        A2 --> A7
    end

    subgraph L2["② 상황 인지 계층 · perception"]
        B1["카메라"]
        B2["YOLO 인식"]
        B7["비정형 인식"]
        B5["형태 분류"]
        B3["위치 · 크기"]
        B6["형태별 크기 · 자세"]
        B9["잡을 수 있는 공간"]
        B4["상품 속성 확인"]
        B8{"찾는 물건이<br/>보이나?"}
        B1 -->|"Topic<br/>/camera/color · depth"| B2
        B2 --> B7 --> B5 --> B3 --> B6 --> B9 --> B4 --> B8
    end

    subgraph L3["③ 데이터베이스 · MongoDB · db_server"]
        subgraph ONT["온톨로지"]
            subgraph ATTR["물품 속성"]
                O1["크기 · 온도"]
                O2["무게"]
                O3["형태 · 파지 방식"]
                O4["귀중품 · 파손 위험"]
            end
            subgraph RULE["포장 규칙"]
                R1["같은 물체끼리"]
                R2["냉장품 같은 구역"]
                R3["무거운 것 아래"]
                R4["치우기 규칙"]
                R5["아이스팩 규칙"]
                R6["귀중품 포장 규칙<br/>완충재 · 위치 · 기록"]
            end
        end
        BOX["상자 정보<br/>소 1호 · 중 2호 · 대 2-1호"]
        RUN[("회차 기록<br/>+ 귀중품 확인 이미지")]
    end

    subgraph L4["④ 동작 계획 계층 · packing_planner"]
        D9["치우기 계획"]
        D1["매칭<br/>지정 · 제외"]
        D2["적재 우선순위"]
        D6["무게 기반 층 배치"]
        D8["파손 · 귀중품 배치"]
        D10["귀중품 포장 계획<br/>완충재 위치 · 중앙 상단"]
        D3["층별 적재 계획"]
        D7["형태별 점유 공간"]
        D4["3D Bin Packing"]
        D11["아이스팩 배치 계획"]
        D5["배치 유효성 검사"]
        D1 --> D2 --> D6 --> D8 --> D10 --> D3 --> D7 --> D4 --> D11 --> D5
    end

    subgraph L5["⑤ 동작 제어 계층 · robot_control"]
        E1["ROS 2 Action Server"]
        E6["물건 치우기"]
        E0["상자 접기"]
        E5["형태별 파지 전략"]
        E7["그립 힘 제한"]
        E2["상품 파지"]
        E11["파지 위치 확인"]
        E8["완충재 배치<br/>귀중품일 때"]
        E3["계획된 위치에 적재"]
        E12["중간 이미지 확인"]
        E10["아이스팩 파지 · 배치"]
        E4["카메라로 최종 결과 확인"]
        E9["귀중품 포장 확인 이미지"]
        X1["예외 처리<br/>재시도 N회 → 중단"]
        E1 --> E0 --> E5 --> E7 --> E2 --> E11 --> E8 --> E3 --> E12
        E12 -->|"다음 물건"| E5
        E12 -->|"물건 다 놓음"| E10 --> E4 --> E9
        E11 -. "N회 실패" .-> X1
        E12 -. "N회 실패" .-> X1
    end

    subgraph L6["⑥ UI · ui"]
        G1["사용할 상자 표시"]
        G3["적재 계획 미리 보기"]
        G4["진행 화면 + 중간 이미지"]
        G2["응답 · 예외 알림"]
    end

    F["포장 완료"]

    U -->|"음성<br/>마이크"| A1
    A3 -->|"Topic<br/>/order"| D1
    A7 -->|"Topic<br/>/response"| G2
    B8 -->|"보임 · Service<br/>/perception/objects"| D1
    B8 -->|"안 보임 · Service<br/>/perception/objects"| D9
    ATTR -->|"Service<br/>/ontology/dict"| B4
    ATTR -->|"Service<br/>/ontology/dict"| E5
    ATTR -->|"Service<br/>/ontology/dict"| E7
    ONT -->|"Service<br/>/ontology/dict"| D9
    RULE -->|"Service<br/>/ontology/dict"| D2
    RULE -->|"Service<br/>/ontology/dict"| D6
    ONT -->|"Service<br/>/ontology/dict"| D8
    RULE -->|"Service<br/>/ontology/dict"| D10
    RULE -->|"Service<br/>/ontology/dict"| D11
    D9 -->|"Action goal<br/>/clear_object"| E6
    E6 -. "Action result → 객체 인식 다시<br/>Service /perception/objects" .-> B1
    D4 -->|"Topic<br/>/alert box_selected"| G1
    BOX -->|"Service<br/>/db/box"| D4
    D5 -->|"Topic<br/>/plan/preview"| G3
    G3 -->|"Service<br/>/plan/confirm"| D5
    D5 -->|"확인 후 Action goal<br/>/pack"| E1
    E1 -->|"Action feedback<br/>/pack · 중간 이미지"| G4
    E11 -.->|"Service<br/>/perception/check"| L2
    E12 -.->|"Service<br/>/perception/check"| L2
    E9 -.->|"Service<br/>/perception/check"| L2
    E11 -. "파지 실패 → 재인식" .-> B1
    E12 -. "적재 오차 → 재계획" .-> D1
    E9 -->|"Action result<br/>/pack"| F
    F -->|"Service<br/>/db/save_run"| RUN
    E4 -. "Action result 실패<br/>→ 재인식 · 재계획" .-> D1
    X1 -->|"Topic<br/>/alert"| G2

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef old fill:#e5e7eb,color:#111,stroke:#9ca3af
    class A6,R6,D10,E8,E9 new
    class U,A1,A2,A4,A5,A3,A7,B1,B2,B7,B5,B3,B6,B9,B4,B8,O1,O2,O3,O4,R1,R2,R3,R4,R5,BOX,RUN,D9,D1,D2,D6,D8,D3,D7,D4,D11,D5,E1,E6,E0,E5,E7,E2,E11,E3,E12,E10,E4,X1,G1,G3,G4,G2,F old
    style ONT fill:#ecfdf5,stroke:#059669
```

**완료 기준 (제안)**: 귀중품이 포함된 주문에서 귀중품 포장 규칙대로 완충재와 위치가 지켜지고, 확인 이미지가 회차 기록에 남는다.

---

## 결정사항 기능 배정 (HOTEASIK 안, 2026-11-26)

| 기능 | Phase | 이유 |
|---|---|---|
| 상자 크기 선택 (소 1호 · 중 2호 · 대 2-1호) | 1 | Bin Packing 적재 전에 정한다. 처음엔 UI 선택 → 2026-11-27 계획이 자동 선택으로 바꿈 |
| 아이스팩 배치 | 3 | 비정형 물체 |
| 물건을 잡을 수 있는 공간 탐색 | 1 | 형태별 파지 전략과 같이 |
| 파지 위치 확인 · 작업 중간 이미지 확인 | 3 | 물건 찾기 · 재인식 루프와 같이 |
| 적재 계획 미리 보기 (흐름도 + 3D) · 진행 화면 (UI) | 2 | 형태가 다양해질 때 계획 확인이 필요 |
| 응답 ("작업을 시작할게요", `/response` Topic) | 1 | 음성 요청과 바로 연결 |
| 예외 처리 (재시도 N회 · 중단 · 알림) | 1부터 단계별 | 초기 흐름도의 "실패 시 재인식 및 재계획"이 시작점 |
| MongoDB 회차별 기록 (이미지 · 좌표 · 로그) | 1 | 초기 흐름도의 "결과 저장" |
| LLM 멀티에이전트 · 파인튜닝 | 학습 트랙 | Phase 1부터 병행 |

## 결정사항 반영

아래 변경은 `docs/설계/결정사항.md`에 반영했다. (2026-11-26 공통)

| 항목 | 이전 결정사항 | 현재 |
|---|---|---|
| 상자 | 우체국 박스 1호 · 2호 + 카메라로 상자 크기 측정 | **소 1호 · 중 2호 · 대 2-1호 중 계획이 자동 선택** (`B001` · `B002` · `B003`, UI는 표시만, 카메라 측정 노드 없음, 2026-11-27) |
| 아이스팩 | 기능 우선순위 2 | Phase 3 (비정형 물체와 함께) |
| 온톨로지 | 속성 5개 (파손 위험 · 가격 · 무게 · 크기 · 온도) | 물품 속성에 **형태** 추가, 포장 규칙을 온톨로지 안에 둠 |

## 미정 · 확인 필요
- Phase별 실제 물건 목록 (상자형 · 원통 · 육각기둥 · 단지 · 비정형 · 귀중품 각각 무엇인지)
- ~~상자 내부 크기 실측~~ → 1 · 2 · 2-1호 실측 완료. 2-1호 외경 실측 확인
- 상자 접기: 펼친 상자에서 시작하는지, RG2로 가능한지
- "같은 물체끼리"의 기준: 같은 품목 / 같은 온도 / 같은 형태
- 물건 찾기에서 치운 물건을 둘 임시 위치, 다시 제자리에 돌려놓는지
- 귀중품 포장 방식 (완충재 종류, 별도 포장 여부)
- 비정형 물체의 범위 (봉지 · 과일 · 아이스팩 등)
- 재시도 횟수 N (지금 `planner.yaml` `retry_max: 3`, 확정 전)
- ~~ROS 2 패키지 이름 (통합)~~ → 위 "계층 → ROS 2 패키지" 표
