# 정리 방법 · 최소 상자 결정 에이전트 (시험 환경)

OpenAI + LangChain 에이전트가 **tool** 로 카메라 인식 · DB 물성 · 상자 배치 계산을 불러
**정리 방법(투입 순서 · 모으기 · 세우기)** 과 **물건이 다 들어가는 가장 작은 상자**를 정하고,
물건을 놓을 때마다 **손목 카메라(RealSense) · 고정 카메라(C270)로 확인하는 폐루프**로 끝까지 진행한다.
유의미한 결과가 나오면 cobot2 `ws/src/packing_planner` 로 옮긴다.

## 구조
```
config.yaml            모델 · 카메라 · 인식기 · 폐루프 허용치
data/ontology_dict.json  /ontology/dict 와 같은 모양 (크기 [가로,세로,깊이], 온도 cool/warm/hot)
data/boxes.json          우체국 1 · 2 · 2-1호 내부 실측
data/scenes/*.json       mock 인식 결과 (고정 카메라 장면)
core/                  cobot2 packing_planner 의 bin_packing.py · ems_packing.py 복사본 (import 경로만 수정)
agent/
  data_store.py        물성 · 상자 · 설정 · API 키
  perception.py        카메라(v4l · ROS 토픽 · 파일) + 인식기(mock · yolo)
  packing_engine.py    결정론 계산: try_pack, 부분 재계획(EMS + 모서리 탐색), 실제 자리 검사, 정답 기준
  motion_cost.py       로봇 움직임 비용 (이동 거리 · 손목 회전 · 밀어서 세우기 → 예상 시간)
  robot_sim.py         가상 로봇(밀림 · 떨어뜨림 · 돌아감 고장 주입) · 가상 관측
  session.py           상태 기계 + 하네스(작은 상자 먼저 · 확인 없이 다음 금지 · 재시도 제한)
  tools.py             LangChain tool 12개
  llm_agent.py         create_agent + 시스템 프롬프트
  baseline.py          LLM 없는 규칙 정책 (비교 기준)
run.py                 장면 하나 실행
eval.py                baseline vs LLM 비교표
tools/view3d.py        결과 3D 뷰어 HTML (three.js CDN, 단계 슬라이더 · 목표 점선 vs 실제 자리 · 폐루프 기록)
tests/                 pytest
```

## 흐름
```
observe_table(고정 C270) → get_properties(DB) → list_boxes
→ try_pack(1호) ✗ → try_pack(order·group 바꿔 재시도) → try_pack(2호) ✓
→ optimize_motion(2호): 다 들어가는 후보 전부 × 움직임 비용 → 가장 작은 계획
→ commit_plan (더 작은 상자 시도 안 했으면 거부)
→ [execute_next_step → verify_step(손목 RealSense + 고정 C270)] × N
     ok → 다음 / offset·rotated → retry_step → (소진) accept_step → 막힌 단계 있으면 replan_remaining
     collision·missing → retry_step → 안 되면 abort
→ final_check
```

## 실행
```bash
cd /home/ms-01/Desktop/claude/test
python3 -m pytest -q tests                                   # 결정론 부분 시험
python3 run.py --scene data/scenes/s1_four.json              # baseline
python3 run.py --scene data/scenes/s1_four.json --mode llm --fault 2:offset:0:14:always
python3 eval.py --llm                                        # 10가지 경우 비교 (OpenAI 요금 발생)
python3 tools/camera_check.py                                # 두 카메라 사진 1장씩 저장
python3 run.py --scene data/scenes/s1_four.json --fault 2:offset:0:14:always --view   # 실행 후 3D 보기
python3 tools/view3d.py --open                               # 최근 eval 폴더 전체를 3D로 (runs/view3d.html, 주소 끝 #번호로 경우 선택)
python3 tools/view3d.py --compare --open                     # baseline · LLM 좌우 비교 (eval.py --llm 결과, 주소 끝 #cmp/번호)
```
- 키: 환경변수 `OPENAI_API_KEY` → `test/.env` → `config.yaml` 의 `env_fallback` 순서로 찾는다. 키는 출력 · 기록하지 않는다.
- 고장 주입: `<단계>:offset:<dx>:<dy>` · `<단계>:drop` · `<단계>:rotate`, 끝에 `:always` 면 다시 놓아도 계속.
- 결과: `runs/<시각>_<장면>_<모드>/report.json` (이벤트 · 단계 · LLM tool 호출), `runs/eval_*/summary.md`

## 포장 조건 (`config.yaml rules`, `agent/rules.py`)
| 조건 | 판정 (어기면 확정 거부 · 최소 상자 판단에서도 제외) |
|---|---|
| 같은 온도끼리 | 같은 온도 물건들을 감싸는 3D 범위 안에 다른 온도 물건이 끼면 위반 |
| 차가운 것 아래 | 냉장 · 냉동품이 상온 물건 위에 있으면 위반 (바닥 또는 차가운 물건 위만) |
| 무거운 것 아래 | 위에 겹쳐 놓인 물건이 아래 물건보다 무거우면 위반 |
| 귀중품 위로 | 귀중품 위에 물건이 있거나, 귀중품을 일반 물건보다 먼저 놓으면 위반 |
| 같은 물체끼리 | (기본 off) 같은 온도끼리와 같은 판정을 상품별로 |
- 계획(목표 자리)뿐 아니라 놓을 때마다 **실제 자리로도 검사** (verify_step `rule_violation`, final_check)
- EMS 는 늘 낮은 자리부터 채워 조건을 지키는 배치를 놓치므로 `rule_search` (윗면 · 모서리 후보 + 위반 즉시 가지치기) 로 보충
- 시험용 객체 (실측 아님, `_test` 표시): 바나나우유(cool) · 아이스 박스(cool) · 아이스크림 바(cool) · 사탕 케이스(★) · 시계 상자(★) · 반지 케이스(★)
  - RG2 로 위에서 잡으려면 잡는 폭 ≤ 90mm (최대 110 − 여유 20). 아이스 박스는 처음 폭 120 으로 정했다가 못 잡아서 85 로 바꿈

## 같은 속성끼리 모으기 (`rules.same_attributes`, 기본 on)
- 속성 = 온도 + 무게 구간(가벼움 < 100g ≤ 보통 < 250g ≤ 무거움, `weight_bands_g`) + 귀중품 여부
- 같은 속성 물건들을 감싸는 3D 범위 안에 다른 속성 물건이 끼면 위반 (같은 온도끼리와 같은 판정)
- 탐색: 같은 속성 물건 옆 자리를 먼저 시도. 기본 한도로 못 찾고 '조건 없이는 들어가는' 상자만 2단계 깊은 탐색(최대 30만 자리 · 90초)

## 시험 블록 · 빈틈없이 채우기 장면
- `block_*` 100×60×40 (온도 · 무게만 다름): s14~s19
- `fit_*` 96×69×41: 1호에 2×2×2 = 8개가 꽉 들어가는 크기 (폭 70 이면 안 들어감): s20~s24

## 마지막 계산: 가장 빠른 이동 경로 (`optimize_route`)
- commit_plan 다음, 실행 전 마지막 단계. **배치(자리)는 그대로, 놓는 순서만** 바꿔 로봇 이동 거리를 최소로
- 순서 조건: 그 순간 놓을 수 있어야 함(받침 70% · 손가락 공간 · 측정 여유 · 온도 층) + 귀중품은 일반 물건 뒤
- 물건 ≤ 12개: 부분집합 동적계획법(모든 순서 중 최소, 정확해). 13개 이상: 가장 가까운 '지금 놓을 수 있는' 물건부터 (원래 순서보다 나쁘면 원래 순서)
- 하네스: optimize_route 전에는 execute_next_step 이 막힘. 재계획(replan_remaining) 때는 남은 물건 경로를 자동으로 다시 계산
- 주의: 놓는 순서가 바뀌므로 고장 주입 `--fault <단계>` 의 단계 번호는 경로 최적화 뒤 순서 기준

## 가장 큰 상자에도 다 안 들어갈 때 (`pack_most` → `start_next_box`)
1. 모든 상자를 try_pack 해도 다 안 들어가면 (그 전에는 하네스가 막음) pack_most: 가장 큰 상자에 조건을 지키며 **부피가 가장 큰 묶음**(같으면 개수 많은 쪽)
   - 여러 순서 EMS 로 시작 답 → 그보다 큰 묶음(상품별 개수 조합)만 차례로 검사, 검사 횟수 한도로 결과가 늘 같음
2. commit_plan → optimize_route → 놓기 · 확인 → final_check (left_on_table 알려 줌)
3. start_next_box: 상자를 닫고, 작업대에 남은 물건으로 상태를 새로 정의 (고정 카메라 재촬영 자리, 시험은 mock)
4. 남은 물건만으로 1번(작은 상자부터)부터 다시 판단 → 남은 물건은 더 작은 상자에 들어갈 수 있음
- 리포트: `rounds`(상자마다 결과), `boxes`. 3D 뷰어는 상자마다 따로 보여 줌 ("· 상자 1/2")

## 선호: 아래 부분이 꽉 차 있으면 좋다 (`config.yaml preferences`)
- 거부 사유가 아니라 순위만 바꾼다. 바닥 채움률 = 바닥에 닿은 물건 바닥 면적(원통 · 육각은 실제 면적 비율) / 상자 바닥 면적
- optimize_motion 점수 = 움직임 예상(초) + `floor_fill_weight_s`(기본 40) × (1 − 바닥 채움률)
- 확인한 것: EMS 가 원래 낮은 자리부터 채워 후보 대부분의 바닥 채움률이 같음. s4 에서 51% 계획은 움직임이 17.5초 더 들어 가중치 ≈440 이상이어야 1등

## 움직임 비용 (optimize_motion)
- 후보: 세우기 off/on × (정렬 3 × 배치 기준 3 + 투입 순서 순열 최대 120 × 배치 기준 3) 중 다 들어가는 것
- 경로: 홈 → 집기(이동 높이 = 상자 높이 + 쥔 물건 + 30mm) → (세우기면 멈춤턱) → 놓기 → … → 홈
- 비용(초) = 거리/150mm/s + 손목 회전/30°/s + 잡기·놓기 1.5s + 세우기 10s (모두 `config.yaml motion_cost` 가정값)
- 위치: 홈 TCP (robot.yaml 실측), 상자 · 멈춤턱 (planner.yaml [확인 필요]), 작업대 물건 위치 (mock 장면 가정)

## 아직 가상인 것 (실제 확인 안 함)
- 로봇: `SimRobot`. 실제는 `/pack` Action (robot_control) 으로 바꿀 자리
- 위치 확인: 카메라 사진은 저장하지만 **상자 좌표로 바꾸는 보정(Hand-Eye · 상자 TF)이 없어 위치 판정은 가상 관측**
- 인식: mock 장면. YOLO 4종 모델 완성되면 `detector.kind: yolo`, `yolo_model` 경로 지정
- 작업대 자세: 2D 인식으로는 어느 변이 위인지 몰라 `default_up_axis` (몽쉘 = 옆으로 세움) 사용
