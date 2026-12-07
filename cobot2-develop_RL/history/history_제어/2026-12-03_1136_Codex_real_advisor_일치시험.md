# 실물 잔차 RL advisor 관찰·보정 일치 시험

- 파트: 제어
- 작업자: Codex
- 일시: 2026-12-03 11:36 ~ 11:41 KST
- 사용 AI: Codex (GPT-6)

## 목표
- [확인됨] 지시문의 4번에서 실제 시뮬 reset 관찰과 advisor 관찰을 비교하고, 학습 범위의 행동 → 원본 보정도 검증한다.

## 한 일
- [확인됨] test_real_advisor.py를 만들었다. 학습 run의 config.json과 residual7_config()를 직접 대조했으며 env 설정 필드 차이는 0개이고 ResidualRanges도 일치했다.
- [확인됨] product_id는 P001–P007, 시드는 각각 1–5다. 제품을 고정하고 손목의 인위적인 오프셋·가우시안 잡음만 0으로 뒀다. 시뮬 물리력, 카메라, 나머지 무작위화와 reset 절차는 유지했다. rtol=0, atol=1e-6은 float32 반올림 여유이며 위치 관찰에서는 0.0001 mm다.
- [확인됨] pytest 1회 · 1 failed, 65 passed, 13 subtests passed in 75.78s. 명령은 ws/src에서 PYTHONPATH=cobot2_sim:robot_control MUJOCO_GL=egl python -B -m pytest -q -p no:cacheprovider cobot2_sim/tests였다. yolo venv import 1회 성공 (yolo advisor import ok). CPU 정책 추론의 두 환경 비교는 [3번 기록](2026-12-03_1112_Codex_real_advisor_구현.md)에 있다.
- [확인됨] 관찰 비교 결과는 아래와 같다. 칸 번호는 1부터 세고, 수치는 모델에 전달되는 스케일로 표시한다.

[확인됨] 35/35판 실행, 37칸이 모두 일치한 판은 0판이다.

| 칸 | 차이가 난 판 수 | 대표 사례의 시뮬 값 → advisor 값 |
|---|---|---|
| 16 | 35/35 | P001 seed 1: -0.11618949 → 0 / P001 seed 2: 0.010873192 → 0 |
| 17 | 35/35 | P001 seed 1: -0.093434028 → 0 / P001 seed 2: -0.081052653 → 0 |
| 19 | 21/35 | P001 seed 1: 0.032778107 → 1.2246469e-16 / P001 seed 2: -0.0074627907 → -1.2246469e-16 |
| 20 | 20/35 | P001 seed 1: -0.99946266 → -1 / P001 seed 2: -0.99997216 → -1 |
| 27 | 35/35 | P001 seed 1: 0.40900937 → 0.40909091 / P001 seed 2: 0.40900642 → 0.40909091 |
| 29 | 2/35 | P001 seed 2: 2.4651963e-06 → 0 / P002 seed 5: 4.8891648e-06 → 0 |
| 30 | 2/35 | P001 seed 2: 1.9721458e-06 → 0 / P002 seed 5: 4.0695923e-06 → 0 |
| 31 | 2/35 | P001 seed 2: -6.7378901e-06 → 0 / P002 seed 5: -1.8878598e-05 → 0 |

- [확인됨] 같은 행동 변환 시험은 중립, ±최댓값, 부호가 섞인 두 벡터, 범위를 넘는 행동의 6가지다. 모델 출력을 고정하고 advisor가 반환한 offsets_raw를 실제 config.json의 ResidualRanges를 쓰는 시뮬 함수와 비교했다. 6건 모두 통과했다.
- [확인됨] 백업 diff에서 ws/src에 추가된 파일은 3번 real_advisor.py와 4번 test_real_advisor.py다. 기존 소스 차이는 없다.

## 결정한 것
- [확인됨] 같은 관찰 칸에 반복 차이가 발생해 지시문 J의 멈춤 조건을 적용했다. 기준 입력과 허용 오차를 유지했고 advisor·시뮬 코드는 수정하지 않았다.
- [확인됨] 관찰 일치와 yolo 추론 호환은 별도 결과다. 실물 RefineResult 분포를 대조할 수 있는 샘플은 저장소의 제어 로그와 로컬 ROS 로그에서 찾지 못했다.

### 37칸 출처

| 칸 | 항목 | 단위 | 시뮬 출처 | advisor 입력 |
|---|---|---|---|---|
| 1–7 | 상품 원핫 | 0/1 | approach_observation.py:52 | 전달받은 상품 ID |
| 8–10 | 자세 원핫 | 0/1 | approach_observation.py:53, approach_grasp_env.py:235 | 전달받은 측정의 윗면 높이로 자세 추정 |
| 11–13 | 상품 x·y·z 크기 | m × 10 | approach_observation.py:54 | 학습 DB 스냅샷 크기 |
| 14 | 상품 질량 | kg | approach_observation.py:55 | 학습 상품 질량 |
| 15 | 상품 힘 상한 | N ÷ 12 | approach_observation.py:55, approach_grasp_env.py:119 | 학습 상품 상한과 YAML 기준 힘으로 동일한 상한 계산 |
| 16–18 | TCP 대비 중심 x·y와 윗면 z | m × 10 | approach_observation.py:73 | 마지막 측정과 가상 시작 TCP의 차 |
| 19–20 | 상대 yaw 사인·코사인 | 무차원 | approach_observation.py:76 | 마지막 측정 yaw와 가상 시작 yaw 사용 |
| 21–22 | 실측 윤곽 긴 변·짧은 변 | mm ÷ 100 | approach_observation.py:78 | Measurement 윤곽 |
| 23–24 | 측정 유효·나이 | 0/1 · 스텝 ÷ 10 | approach_observation.py:78 | 유효한 새 측정이어서 1, 0 |
| 25–26 | 작업대 기준 TCP 높이·기울기 | m × 10 · rad ÷ 최대 rad | approach_observation.py:57 | 가상 시작 z와 학습 설정의 초기 기울기 |
| 27–28 | 벌림 폭·잡힘 | mm ÷ 110 · 0/1 | approach_observation.py:58 | 명령 폭 계산과 잡힘 0 |
| 29–31 | 손목 힘 x·y·z | N ÷ 50 | approach_observation.py:59, approach_grasp_env.py:508 | 시작 추론에서 0 |
| 32–33 | 설정 힘·스텝 진행률 | N ÷ 12 · 비율 | approach_observation.py:60 | MIN_FORCE_N 3 N, 진행률 0 |
| 34–37 | 여분 | 0 | approach_observation.py:61 | 동일 함수가 0으로 채움 |

### 행동 → 보정값 변환

| 행동 인덱스(0부터) | 보정 | 원본 학습 범위 | 실물 적용 상한 |
|---|---|---|---|
| 0 | 깊이 | −0.005~+0.020 m | 전체 깊이 최대 30 mm, 추정 작업대 여유 3 mm |
| 1 | 옆 | ±0.005 m | ±5 mm, BASE의 닫힘 방향 |
| 4 | 기울기 | ±0.1745329252 rad | 0° |
| 5 | 힘 | 시뮬 힘 비율 ±0.3 | 시뮬 범위에서 N 차로 바꾼 뒤 실물 기준 ±30%, RG2 3~40 N |

## 산출물
- [확인됨] ws/src/cobot2_sim/tests/test_real_advisor.py와 이 제어 history 기록.

## 참고 자료
- [확인됨] 2026-12-03 Codex 지시문 G·J, 3번 구현 기록, P001–P007 학습 config.json, approach_grasp_env.py, approach_observation.py, gym_residual.py. 저장소 내 코드를 재사용했다.

## 다른 파트 영향
- [확인됨] pytest만 추가했다. 실물 pick_test·pack_server, DB·ROS 인터페이스에는 변화가 없다.

## 미해결 · 질문
- [확인됨] 시뮬은 첫 측정으로 시작 자세를 정하고 이동한 다음 다시 잰다. 마지막 관찰에는 물리 엔진의 실제 TCP, 그리퍼 실제 폭과 손목 힘이 들어간다. 방향은 신뢰 조건을 만족할 때만 다시 맞춘다 (approach_grasp_env.py:230, :277, :515). advisor는 마지막 Measurement 한 장으로 가상 위치와 방향을 만든다 (real_advisor.py:172).
- [추정] TCP 상대 위치의 차이는 첫 측정과 최종 TCP 정보가 소실되는 구조에서 비롯한다. 시작 회전과 폭·힘의 차이는 명령한 값과 물리 엔진이 돌려준 값의 차이를 포함한다.
- [확인됨] 3번의 세 확인 항목은 동일하다. 힘 비율 → N은 approach_rule.py:90·94와 approach_grasp_env.py:386으로 확인했다. 옆 방향은 시뮬 닫힘 BASE 방향과 실물 물체 좌표를 연결할 때 부호 확인이 필요하다 (approach_rule.py:62, grasp_geometry.py:234). MuJoCo 모델 생성은 인스턴스 생성 경로이며 yolo에서 advisor import가 성공했다 (environment.py:259, multi_item_scene.py:179).
- [확인됨] 별도 VecNormalize는 학습 코드에 없으며 관찰 함수의 스케일링을 사용한다 (train_residual_ppo.py:104, approach_observation.py:50).

## 다음 할 일
- [확인됨] 정확한 관찰 일치를 위한 자료로 첫 측정과 시작 TCP·그리퍼 상태를 추가할지 결정한 뒤, 같은 35판 설정으로 다시 확인한다. 실물 RefineResult 분포는 실제 샘플을 얻은 뒤 별도로 확인한다.
- [확인됨] 5번 연결 시 현재 호출은 advise(product_id, measurement, model_path, config_path=None)이다. 이 API 변경 여부는 관찰 일치 결과를 반영해 정한다. 보정을 적용하는 경우 기존 재계획과 안전 검사를 거쳐야 한다.
