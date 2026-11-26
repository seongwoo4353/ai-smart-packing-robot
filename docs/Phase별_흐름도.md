# Phase별 개발 흐름도 (제안)

> 근거: `docs/초기_흐름도.md`, `docs/결정사항.md` (결정사항 우선)
> 상태: **제안**. 공통 파트 회의에서 단계 구분 · 완료 기준을 확정한다.
> 원칙: 매 Phase가 끝나면 **처음부터 끝까지 한 번 돌아가는 시스템**이 있어야 한다. 앞 Phase 결과 위에 기능을 하나씩 더하고, **Phase 7 = 모든 기능이 들어간 최종 시스템**이다.
> 그림에서 **진하게 칠한 상자 = 그 Phase에 새로 들어가는 기능**, 회색 = 이전 Phase에서 만든 것, 점선 = 임시(나중에 교체).

## 한눈에 보기

| Phase | 이름 | 핵심 결과 | 주로 맡는 파트 |
|---|---|---|---|
| 1 | 최소 파이프라인 | 음성으로 물건 1개를 고정 위치에서 집어 상자에 넣음 | 음성·LLM, 제어, 통합 |
| 2 | 인지 연동 | 카메라로 물건 종류 · 위치 · 회전을 찾아 집음 | 인지, 통합(보정) |
| 3 | 온톨로지 기반 적재 | 속성(파손 · 가격 · 무게 · 크기 · 온도)에 따라 순서 · 위치를 계획해 여러 개 적재 | DB·온톨로지, 계획 |
| 4 | 완충재(아이스팩) | 냉장 물건이 있으면 아이스팩 배치 | 계획, 인지, 제어 |
| 5 | 확인 · 예외 처리 | 파지 위치 확인, 중간 이미지 확인, 재시도 · 재계획 · 중단 | 인지, 제어, 통합 |
| 6 | UI · 기록 | 적재 계획 미리 보기(흐름도 + 3D), 진행 화면, 회차별 MongoDB 기록 | UI, DB·온톨로지 |
| 7 | 고도화 · 시연 (최종) | LLM 멀티에이전트 · 파인튜닝, 응답 · TTS, 전체 launch, 평가 | 전 파트 |

```mermaid
flowchart LR
    P1["Phase 1<br/>최소 파이프라인"] --> P2["Phase 2<br/>인지 연동"] --> P3["Phase 3<br/>온톨로지 적재"] --> P4["Phase 4<br/>아이스팩"] --> P5["Phase 5<br/>확인 · 예외"] --> P6["Phase 6<br/>UI · 기록"] --> P7["Phase 7<br/>고도화 · 시연<br/>(최종)"]
```

> Phase 4~6은 서로 의존이 적어 **병렬 진행**할 수 있다. (단, 시연 전 Phase 7에서 모두 합친다)

## 모델 학습 트랙 (Phase 1부터 병행)

모델 학습은 데이터 수집 · 라벨링 · 학습 · 재학습에 시간이 오래 걸리므로 **Phase 1에서 바로 시작**해 뒤 Phase와 나란히 진행한다. 각 Phase는 그 시점까지 나온 모델을 가져다 쓴다.

| 모델 | 파트 | Phase 1 | Phase 2 | Phase 3~4 | Phase 5~7 |
|---|---|---|---|---|---|
| 객체 인식 YOLO-seg | 인지 | 이미지 수집 · 라벨링(Grounding DINO + SAM 보조) · **1차 학습** | 1차 모델 적용, 오인식 데이터로 재학습 | `ice_pack` · 상자 클래스 추가 학습 | 시연 환경(조명 · 배치)에서 최종 재학습 |
| LLM 파인튜닝 | 음성·LLM | 주문 문장 → 주문 JSON 데이터셋 수집 시작, 파인튜닝 방식 결정 | **1차 파인튜닝**, 프롬프트 방식과 비교 | 조건(`conditions`) · 되묻기 데이터 추가 | 최종 모델 선택 · 적용 |
| 호출어 (선택) | 음성·LLM | 기존 `hello_rokey` 사용 | 필요하면 팀 호출어 학습 | | |

```mermaid
flowchart LR
    subgraph TRAIN["학습 트랙 (병행)"]
        direction LR
        T1["P1: 데이터 수집 · 라벨링<br/>1차 학습 시작"] --> T2["P2: 1차 모델 적용<br/>재학습 · 파인튜닝 1차"] --> T3["P3~4: 클래스 · 데이터 추가"] --> T4["P5~7: 시연 환경 최종 학습"]
    end
    T1 -. 모델 제공 .-> P2["Phase 2 인지 연동"]
    T2 -. 모델 제공 .-> P3["Phase 3 온톨로지 적재"]
    T3 -. 모델 제공 .-> P4["Phase 4 아이스팩"]
    T4 -. 최종 모델 .-> P7["Phase 7 최종"]
```

> **선행 조건**: 학습을 시작하려면 **적재 물건 확정**이 먼저다. Phase 1 첫 주 안에 공통 파트에서 확정해야 학습 트랙이 밀리지 않는다.

---

## Phase 1: 최소 파이프라인

**목표**: 음성 요청 → 주문 JSON → 로봇이 물건 1개를 **미리 정한 좌표**에서 집어 **상자 고정 위치**에 놓는다. 인식 · 온톨로지 없이 끝까지 연결되는지 확인.

| 파트 | 할 일 |
|---|---|
| 음성·LLM | 노트북 마이크 → VAD 녹음 → STT(whisper-1) → LLM 주문 JSON (`/voice/order`, `/order`) ✅ 기초 구현 |
| 제어 | M0609 + RG2 연결, 고정 좌표 pick & place, 적재 Action Server 뼈대 |
| 통합 | 패키지 구조, 토픽 · 서비스 이름, 주문 → 제어 연결 노드, 선반 좌표계(Y−) 정의 |
| 인지 | **(학습 트랙)** 카메라 기종 결정, 물건 이미지 수집 · 라벨링, YOLO-seg 1차 학습 시작 |
| 음성·LLM | **(학습 트랙)** 파인튜닝용 주문 문장 · JSON 데이터셋 수집 시작, 파인튜닝 방식(API / 로컬 LoRA) 결정 |
| 공통 | **적재 물건 확정** (학습 트랙이 여기에 달림, **가장 먼저**) |

```mermaid
flowchart TB
    U["사용자 음성 요청"] --> WW["호출어<br/>hello rokey"]
    WW --> VAD["VAD 녹음<br/>노트북 마이크"]
    VAD --> STT["STT<br/>whisper-1"]
    STT --> LLM["LLM 주문 분석<br/>물건 · 수량 · 조건"]
    LLM --> ORD["주문 JSON<br/>/order"]
    FIX["고정 좌표표<br/>물건별 집는 위치 · 놓는 위치"]:::temp
    ORD --> ACT["적재 Action Server"]
    FIX -.-> ACT
    ACT --> PICK["파지 M0609 + RG2"] --> PLACE["상자 고정 위치에 적재"] --> DONE["완료"]

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef temp fill:#fff,stroke:#999,stroke-dasharray:5 5,color:#555
    class WW,VAD,STT,LLM,ORD,ACT,PICK,PLACE,DONE new
```

**완료 기준**: "계란 하나 포장해 줘"라고 말하면 로봇이 고정 위치의 물건 1개를 상자에 넣는다. (5회 중 4회 이상)

---

## Phase 2: 인지 연동

**목표**: 고정 좌표표를 **카메라 인식 결과**로 바꾼다. 물건 위치 · 회전 · 크기를 측정하고, 잡을 수 있는 방향을 찾아 집는다.

| 파트 | 할 일 |
|---|---|
| 인지 | RGB-D 카메라 Topic, YOLO-seg 인식(학습 트랙 1차 모델 적용, 오인식 데이터로 재학습), 위치 · 크기 · 회전(minAreaRect), 잡을 수 있는 공간 탐색(RG2 폭 ≤ 110mm) |
| 통합 | 카메라-로봇 보정(Hand-Eye), 선반 · 카메라 · 로봇 베이스 TF |
| 계획 | 주문 ↔ 실제 인식 물건 매칭 (1차: 이름 · 수량만) |
| 음성·LLM | 인식 클래스 이름과 주문 `name` 맞추기, STT 테스트 문장 세트 · 모델 비교, **(학습 트랙)** 1차 파인튜닝 · 프롬프트 방식과 비교 |

```mermaid
flowchart TB
    U["사용자 음성 요청"] --> STT["호출어 · VAD · STT"] --> LLM["LLM 주문 분석"] --> ORD["주문 JSON"]

    subgraph PER["인지"]
        CAM["RGB-D 카메라<br/>Topic"] --> DET["객체 인식<br/>YOLO-seg"]
        DET --> MEAS["위치 · 크기 · 회전 측정"]
        MEAS --> GRSP["잡을 수 있는 공간 탐색"]
    end
    CAL["Hand-Eye 보정 · TF"] --> MEAS

    ORD --> MAT["주문 ↔ 물건 매칭"]
    GRSP --> MAT
    MAT --> ACT["적재 Action"] --> PICK["파지"] --> PLACE["상자 고정 위치에 적재"]:::temp --> DONE["완료"]

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef old fill:#e5e7eb,color:#111,stroke:#9ca3af
    classDef temp fill:#fff,stroke:#999,stroke-dasharray:5 5,color:#555
    class CAM,DET,MEAS,GRSP,CAL,MAT new
    class U,STT,LLM,ORD,ACT,PICK,DONE old
```

**완료 기준**: 선반 위 임의 위치 · 방향의 물건을 인식해 집는다. 위치 오차 ±10mm 이내(제안, 제어 파트와 협의).

---

## Phase 3: 온톨로지 기반 적재 (우선순위 1)

**목표**: 여러 물건을 **온톨로지 속성**에 따라 순서 · 위치를 정해 상자에 쌓는다. 상자 크기는 카메라로 잰다.

| 파트 | 할 일 |
|---|---|
| DB·온톨로지 | MongoDB 온톨로지 스키마 · 값 입력 (파손 위험도 · 가격 · 무게 · 크기 · 온도), 조회 API |
| 계획 | 온톨로지 기반 적재 순서(무거운 것 아래, 파손 · 귀중품 위), 3D 적재 계획(Extreme Point + EMS), 배치 유효성 검사(충돌 · 지지면 · 무게중심 · 접근성) |
| 인지 | 상자 크기 측정 (우체국 1호 · 2호) |
| 제어 | 계획된 목표 좌표 · 자세로 적재, 여러 물건 반복 |
| 음성·LLM | 조건(`conditions`)을 계획 파트가 쓸 수 있는 형식으로 정리 (예: "깨지지 않게" → 파손 우선) |

```mermaid
flowchart TB
    U["사용자 음성 요청"] --> STT["호출어 · VAD · STT"] --> LLM["LLM 주문 분석"] --> ORD["주문 JSON"]

    subgraph PER["인지"]
        CAM["카메라"] --> DET["객체 인식"] --> MEAS["위치 · 크기 · 회전"] --> GRSP["잡을 수 있는 공간"]
        CAM --> BOX["상자 크기 측정"]
    end

    subgraph DBL["DB · 온톨로지 (MongoDB)"]
        ONT[("온톨로지<br/>파손 · 가격 · 무게 · 크기 · 온도")]
    end

    subgraph PLN["계획"]
        MAT["주문 ↔ 물건 매칭"] --> PRI["온톨로지 기반 적재 순서"]
        PRI --> PACK["3D 적재 계획"] --> VAL["배치 유효성 검사"]
    end

    ORD --> MAT
    GRSP --> MAT
    ONT --> MAT
    ONT --> PRI
    BOX --> PACK
    VAL --> ACT["적재 Action"] --> PICK["파지"] --> PLACE["계획 위치에 적재"]
    PLACE -->|다음 물건| PICK
    PLACE -->|전부 완료| DONE["완료"]

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef old fill:#e5e7eb,color:#111,stroke:#9ca3af
    class BOX,ONT,PRI,PACK,VAL,PLACE new
    class U,STT,LLM,ORD,CAM,DET,MEAS,GRSP,MAT,ACT,PICK,DONE old
```

**완료 기준**: 물건 3개 이상 주문 시 온톨로지 규칙대로 순서 · 위치가 정해지고, 파손 0건으로 상자에 적재된다.

---

## Phase 4: 완충재 · 아이스팩 배치 (우선순위 2)

**목표**: 온톨로지 `온도`가 냉장 · 냉동인 물건이 있으면 아이스팩을 함께 배치한다.

| 파트 | 할 일 |
|---|---|
| 계획 | 아이스팩 필요 여부 판단, 위치 계산(냉장품 옆 · 위), 유효성 검사에 포함 |
| 인지 | `ice_pack` 클래스 인식 |
| 제어 | 아이스팩 파지 · 적재 |
| DB·온톨로지 | 아이스팩 속성 등록 |

```mermaid
flowchart TB
    ORD["주문 JSON"] --> MAT["주문 ↔ 물건 매칭"]
    PER["인지<br/>물건 + ice_pack 인식"] --> MAT
    ONT[("온톨로지<br/>온도: 냉장 여부")] --> PRI
    MAT --> PRI["적재 순서"] --> PACK["3D 적재 계획"]
    PACK --> NEED{"냉장품 있음?"}
    NEED -->|예| ICE["아이스팩 배치 계산"] --> VAL["유효성 검사"]
    NEED -->|아니오| VAL
    VAL --> ACT["적재 Action<br/>물건 + 아이스팩"] --> DONE["완료"]

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef old fill:#e5e7eb,color:#111,stroke:#9ca3af
    class NEED,ICE new
    class ORD,MAT,PER,ONT,PRI,PACK,VAL,ACT,DONE old
```

**완료 기준**: 냉장 물건이 포함된 주문에서 아이스팩이 계획 위치에 놓인다.

---

## Phase 5: 확인 · 예외 처리

**목표**: 작업 중간마다 카메라로 확인하고, 실패하면 재인식 · 재계획 · 중단한다.

| 파트 | 할 일 |
|---|---|
| 인지 | 파지 위치 확인, 중간 이미지 확인 판정 (`/perception/check`) |
| 제어 | 확인 결과에 따른 재시도, 안전 정지, 비상 정지 |
| 통합 | 예외 정책: 미인식 · 수량 부족 · 파지 실패 · 적재 오차 · 상자 용량 초과, 재시도 횟수 N |
| 음성·LLM | 주문 단계 예외: 모르는 물건 · 모호한 요청 → 되묻기(`need_clarification`) ✅ 기초 구현 |

```mermaid
flowchart TB
    VAL["배치 유효성 검사"] --> PICK["파지"]
    PICK --> CHK1{"파지 위치 확인"}
    CHK1 -->|성공| PLACE["적재"]
    CHK1 -. "실패: 재인식" .-> CAM["카메라 재인식"]
    CAM -.-> MAT["주문 ↔ 물건 매칭"]
    PLACE --> CHK2{"중간 이미지 확인"}
    CHK2 -->|다음 물건| PICK
    CHK2 -->|전부 완료| DONE["포장 완료"]
    CHK2 -. "실패: 재계획" .-> MAT
    MAT -.-> VAL
    CHK2 -. "N회 실패" .-> STOP["중단 · 알림"]
    CHK1 -. "N회 실패" .-> STOP
    ASK["주문 되묻기<br/>모르는 물건 · 모호함"] -.-> U["사용자"]

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef old fill:#e5e7eb,color:#111,stroke:#9ca3af
    class CHK1,CHK2,CAM,STOP,ASK new
    class VAL,PICK,PLACE,DONE,MAT,U old
```

**완료 기준**: 일부러 물건을 치우거나 어긋나게 둬도 재시도 · 재계획으로 복구하거나, N회 실패 시 안전하게 멈추고 알린다.

---

## Phase 6: UI · 기록

**목표**: 작업 전에 적재 계획을 보여주고 사용자가 확인한 뒤 시작한다. 진행 상황 · 중간 이미지 · 예외를 화면에 띄우고, 회차별 기록을 MongoDB에 남긴다.

| 파트 | 할 일 |
|---|---|
| UI | 적재 계획 미리 보기(작업 흐름도 + 3D 예시도), 확인 · 취소 입력, 진행 상황 · 중간 이미지 · 예외 알림, 회차 기록 조회 |
| DB·온톨로지 | 회차별 저장: 이미지 · 물건 종류 · 위치 · 좌표 · 로그(warm 단계부터, 의미 확정 필요), 저장 API |
| 통합 | 회차 ID(`run_id`) 규칙을 전 파트가 같이 사용 |
| 음성·LLM | 응답 Service(`/response`: "작업을 시작할게요" 등) → UI 표시 |

```mermaid
flowchart TB
    LLM["LLM 주문 분석"] -->|Service| RESP["응답<br/>작업을 시작할게요"]
    VAL["배치 유효성 검사"] --> PREV["적재 계획 미리 보기<br/>흐름도 + 3D 예시도"]
    PREV --> OK{"사용자 확인"}
    OK -->|시작| PICK["적재 Action"]
    OK -->|취소 · 수정| LLM
    PICK -->|feedback| MON["진행 상황 · 중간 이미지 · 예외 알림"]
    RESP --> MON
    PICK --> DONE["포장 완료"]
    DONE --> LOG[("회차별 기록 MongoDB<br/>이미지 · 종류 · 좌표 · 로그")]
    LOG --> HIST["회차 기록 조회"]

    classDef new fill:#2563eb,color:#fff,stroke:#1e40af
    classDef old fill:#e5e7eb,color:#111,stroke:#9ca3af
    class RESP,PREV,OK,MON,LOG,HIST new
    class LLM,VAL,PICK,DONE old
```

**완료 기준**: 미리 보기에서 확인을 누르면 작업이 시작되고, 끝나면 그 회차의 이미지 · 좌표 · 로그를 조회할 수 있다.

---

## Phase 7: 고도화 · 시연 (최종: 모든 기능)

**목표**: 결정사항의 모든 기능을 합치고 LLM을 고도화한 뒤, 시연 시나리오와 평가 지표로 검증한다.

| 파트 | 할 일 |
|---|---|
| 음성·LLM | 하네스 고도화, 멀티에이전트(의도 · 추출 · 조건 해석 · 검증), 파인튜닝 최종 모델 적용(학습은 Phase 1부터 진행), 온톨로지 조회 연동, (필요 시) TTS |
| 통합 | 전체 launch 파일, 실행 순서, 시연 시나리오 |
| 전 파트 | 평가: 적재 성공률, 파손 0건, 소요 시간, 공간 활용률 |
| 공통 | 발표 자료 |

```mermaid
flowchart TB
    U["사용자 음성 요청"] -->|Topic| STT["호출어 · VAD · STT"]
    STT --> LLM["LLM 요청 분석<br/>하네스 · 멀티에이전트 · 파인튜닝"]
    LLM --> ORD["주문 데이터 JSON"]
    LLM -->|Service| RESP["응답: 작업을 시작할게요<br/>(TTS)"]
    LLM -. 모호함 .-> ASK["되묻기"] -.-> U

    subgraph PER["인지"]
        CAM["카메라 (Topic)"] --> DET["객체 인식"]
        DET --> MEAS["위치 · 크기 · 회전 측정"]
        MEAS --> GRSP["잡을 수 있는 공간 탐색"]
        CAM --> BOX["상자 크기 측정"]
    end

    subgraph DBL["DB · 온톨로지 (MongoDB)"]
        ONT[("온톨로지<br/>파손 · 가격 · 무게 · 크기 · 온도")]
        LOG[("회차별 기록<br/>이미지 · 종류 · 좌표 · 로그")]
    end

    subgraph PLN["계획"]
        MAT["주문 ↔ 실제 물건 매칭"] --> PRI["온톨로지 기반 적재 순서"]
        PRI --> PACK["3D 적재 계획"]
        PACK --> ICE["아이스팩 배치"]
        ICE --> VAL["배치 유효성 검사"]
    end

    subgraph UIL["UI"]
        PREV["적재 계획 미리 보기<br/>작업 흐름도 + 3D 예시도"]
        MON["진행 상황 · 중간 이미지 · 예외 알림"]
    end

    subgraph CTL["제어 (Action: 적재)"]
        PICK["파지"] --> CHK1["파지 위치 확인"]
        CHK1 --> PLACE["적재"]
        PLACE --> CHK2["중간 이미지 확인"]
        CHK2 -->|다음 물건| PICK
    end

    ORD --> MAT
    GRSP --> MAT
    BOX --> PACK
    ONT --> MAT
    ONT --> PRI
    ONT -.-> LLM
    VAL --> PREV
    RESP --> MON
    PREV -->|사용자 확인| PICK
    PICK -->|feedback| MON
    CHK2 -->|전부 완료| DONE["포장 완료"]
    DONE --> LOG
    CHK1 -. "실패: 재인식" .-> CAM
    CHK2 -. "실패: 재계획" .-> MAT
    CHK2 -. "N회 실패: 중단 · 알림" .-> MON
```

**완료 기준**: 시연 시나리오(제안: 냉장품 포함 3종 이상 주문 → 미리 보기 확인 → 적재 → 중간 확인 → 완료 · 기록 조회)를 처음부터 끝까지 사람 개입 없이 수행한다.

---

## Phase별 기능 체크 (결정사항 기능이 모두 들어가는지)

| 결정사항 기능 | 들어가는 Phase |
|---|---|
| 음성 요청 · STT · LLM 요청 분석 | 1 (기초), 7 (멀티에이전트 · 파인튜닝 적용) |
| 모델 학습 (YOLO-seg, LLM 파인튜닝) | 학습 트랙: 1에서 시작, 단계별 재학습 |
| 온톨로지 기반 적재 (우선순위 1) | 3 |
| 아이스팩 배치 (우선순위 2) | 4 |
| 상자 크기 측정 | 3 |
| 적재 계획 미리 보기 (흐름도 + 3D) | 6 |
| 작업 중간마다 이미지 확인 | 5 |
| 파지 위치 확인 | 5 |
| 잡을 수 있는 공간 탐색 | 2 |
| 예외 처리 | 5 (주문 되묻기는 1에서 기초) |
| 응답 Service ("작업을 시작할게요") | 6 |
| MongoDB 회차별 기록 · 로그 | 6 |
| Topic / Service / Action 통신 | 1부터 단계별 |

## 미정 · 확인 필요 (Phase 진행에 걸리는 것)
- **적재 물건 확정** → Phase 1 학습 트랙 시작 조건 (가장 급함), Phase 3 온톨로지 값
- 우체국 박스 실측 → Phase 3
- RGB-D 카메라 사용 여부 → Phase 2
- 로그 "warm 단계부터" 의미 → Phase 6
- 파인튜닝 방식 · 대상 (API 파인튜닝 / 로컬 LoRA) → Phase 1에 결정
- 각 Phase 완료 기준의 수치 (성공 횟수, 허용 오차 mm)
