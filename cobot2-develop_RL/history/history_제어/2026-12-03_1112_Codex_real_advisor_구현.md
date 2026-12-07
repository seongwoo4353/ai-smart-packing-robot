# 실물 잔차 RL advisor 구현

- 파트: 제어
- 작업자: Codex
- 일시: 2026-12-03 11:12 ~ 11:23 KST
- 사용 AI: Codex (GPT-6)

## 목표
- [확인됨] 사용자 승인 범위인 지시문 3번을 수행한다. 37칸 관찰로 PPO 추론을 한 번 하고, 실물 보정 한도를 적용한다.

## 한 일
- [확인됨] 시작 전 diff -qr --no-dereference로 ws/src와 사용자 백업이 일치함을 확인했다. 최종 비교에서 ws/src 차이는 새 real_advisor.py 한 개다.
- [확인됨] real_advisor.py:66의 advise에서 학습 설정·상품 ID·측정값을 검증한 뒤 StepState를 채우고 시뮬의 observation()·offsets_from_action()을 호출한다. 번호 4 시험에 쓸 build_observation()도 제공한다.
- [확인됨] NumPy 2.2.6에서 저장한 모델을 yolo NumPy 1.26.4에서 직접 읽을 때 ModuleNotFoundError: No module named 'numpy._core.numeric'을 확인했다. ZIP의 data에서 이 경로를 참조한 필드는 _last_obs, _last_episode_starts, observation_space, action_space다.
- [확인됨] real_advisor.py:202의 추론 전용 로더는 해당 오류에서만 SB3 custom_objects를 쓴다. 학습 상태 두 항목은 None으로 두고, 두 Box는 ACTION_SIZE·OBS_SIZE와 gym_residual.py:60의 경계·float32로 재구성한다. 재구성 전 ZIP에 남은 shape·dtype·low·high를 검사한다. 원본 ZIP의 가중치와 yolo 패키지를 사용했다.
- [확인됨] 새 모듈 확인은 import 1회, 두 환경 추론 비교 2회다. import 때 SB3를 가져오거나 MuJoCo 모델을 열지 않았다. 추론 비교에서 P003 같은 측정의 관찰, 원본 보정, 제한 후 보정이 두 환경에서 모두 동일했다. 첫 회에서는 실패 경로 9건의 영 보정과 최대 행동의 제한을 확인했다. 최종 회에서는 저장 공간과 잘못된 행동 경계의 비교가 거부되는 것을 추가 확인했다.
- [확인됨] P003 실모델 예에서 원본 깊이 +6.965 mm를 +1.0 mm로 잘랐다. 강제로 가장 큰 행동을 주면 깊이 +1.0 mm, 옆 +5.0 mm, 기울기 0°, 힘 +1.0 N으로 제한됐다.
- [확인됨] 시뮬 P004 seed 1을 추적한 2회에서 동일한 8칸 차이를 관찰했다. 1부터 센 (칸, 시뮬, advisor) 값은 (16, −0.0754568, 0), (17, −0.1422316, 0), (19, −0.0075188, 0), (20, −0.9999717, −1), (27, 0.8180791, 0.8181818), (29, 0.0083388, 0), (30, −0.0116038, 0), (31, −0.0219542, 0)이다. 관찰된 차이이며 G1의 물건·시드 행렬은 아직 실행하지 않았다.
- [확인됨] 기존 시뮬 pytest 1회가 통과했다. 결과는 59 passed, 13 subtests passed in 53.79s였다. 명령은 python -B -m pytest -q -p no:cacheprovider ws/src/cobot2_sim/tests였다.
- [확인됨] 학습 코드 train_residual_ppo.py:104와 시뮬 패키지 검색을 확인했다. 별도 VecNormalize 사용 없이 observation()의 스케일링을 사용한다.

## 결정한 것
- [확인됨] 관찰은 아래의 동일한 스케일·순서를 적용한다. 숫자는 관찰 벡터의 1부터 센 칸이다.
- [확인됨] 가상 시작 자세는 학습 설정 마지막 높이(+100 mm), DB 자세별 높이 및 벌림, 학습의 손끝 보정을 사용한다. v1.6 모델의 width_table 최대 벌림은 손끝 길이 203·206·209 mm에서 약 104.069383 mm였다.
- [확인됨] 범위 밖 측정의 기준은 학습 작업 범위와 safety.region_margin_m, 자세 높이 차이 20 mm, 예상 윤곽 초과 30 mm다. 높이·윤곽 수치는 robot.yaml camera_scan 기준을 참고했다. 근접 영상의 윤곽 잘림을 허용하기 위해 윤곽은 상한을 검사한다.
- [확인됨] 프로젝트 코드에 반영한 안전 제한은 추정 파지 높이로 계산한다. 실제 장착 손끝과 로봇 경로의 검증은 5번 연결 시험에서 해야 한다.

### 관찰 37칸 출처

| 칸 | 항목 | 관찰 벡터 단위 | 시뮬 출처 | advisor 입력 |
|---|---|---|---|---|
| 1–7 | 상품 원핫 | 0 또는 1 | approach_observation.py:52 | 전달받은 P001–P007 |
| 8–10 | 자세 원핫 | 0 또는 1 | approach_observation.py:53, approach_grasp_env.py:234 | 측정 높이와 같은 DB 자세 표로 판단 |
| 11–13 | 상품 x·y·z 크기 | m × 10 | approach_observation.py:54 | grasp_items.load_items의 상품 크기 |
| 14 | 상품 질량 | kg | approach_observation.py:55 | 같은 항목의 학습 질량 |
| 15 | 힘 상한 | N ÷ 12 | approach_observation.py:55, approach_grasp_env.py:120 | 상품 학습 힘 상한과 YAML의 기준 힘을 사용한 시뮬 상한 |
| 16 | TCP 기준 측정 중심 x | m × 10 | approach_observation.py:73 | Measurement x에서 가상 시작 TCP x를 뺌 |
| 17 | TCP 기준 측정 중심 y | m × 10 | approach_observation.py:74 | Measurement y에서 가상 시작 TCP y를 뺌 |
| 18 | TCP 기준 측정 윗면 z | m × 10 | approach_observation.py:75 | Measurement 윗면에서 가상 시작 TCP z를 뺌 |
| 19 | 상대 yaw 사인 | 무차원 | approach_observation.py:76 | Measurement yaw와 grasp_yaw의 차이 |
| 20 | 상대 yaw 코사인 | 무차원 | approach_observation.py:76 | 19와 같은 상대각 |
| 21 | 윤곽 긴 변 | mm ÷ 100 | approach_observation.py:78 | Measurement 긴 변 |
| 22 | 윤곽 짧은 변 | mm ÷ 100 | approach_observation.py:78 | Measurement 짧은 변 |
| 23 | 측정 유효 여부 | 0 또는 1 | approach_observation.py:78 | 검증된 Measurement에서 1 |
| 24 | 측정 나이 | 스텝 ÷ 10 | approach_observation.py:78 | 새 측정으로 0 |
| 25 | 작업대 기준 TCP 높이 | m × 10 | approach_observation.py:57 | 가상 시작 TCP z |
| 26 | 기울기 | rad ÷ 최대 rad | approach_observation.py:57 | v1.6 설정의 시작 기울기 0 |
| 27 | 그리퍼 폭 | mm ÷ 110 | approach_observation.py:58 | 계산한 시작 벌림 폭 |
| 28 | 잡힘 여부 | 0 또는 1 | approach_observation.py:58 | 열려 있으므로 0 |
| 29–31 | 손목 힘 x·y·z | N ÷ 50 | approach_observation.py:59, approach_grasp_env.py:508 | 영점 직후 값을 가정해 0 |
| 32 | 설정 파지 힘 | N ÷ 12 | approach_observation.py:60, approach_grasp_env.py:152 | MIN_FORCE_N 3 N |
| 33 | 스텝 진행률 | 스텝 ÷ 최대 스텝 | approach_observation.py:60 | 시작 시점 0 |
| 34–37 | 여분 | 0 | approach_observation.py:61 | 같은 함수가 0으로 채움 |

### 행동·보정 변환

| 행동 배열의 인덱스(0부터) | 항목 | 원본 학습 범위 | 제한 후 실물 보정 |
|---|---|---|---|
| 0 | 깊이 | −5~+20 mm를 m로 반환 | 양수는 깊어짐. 추정 전체 깊이 30 mm 이내와 작업대 여유 3 mm 적용 |
| 1 | 옆 | ±5 mm를 m로 반환 | ±5 mm. signed BASE 방향을 Advice.closing_yaw_deg로 전달 |
| 4 | 기울기 | ±10°를 rad로 반환 | 0° |
| 5 | 힘 | 시뮬 기준 힘 비율에 ±0.30 | 시뮬 힘 차를 N으로 변환한 뒤 실물 기준 ±30% 및 RG2 3~40 N 범위 적용 |

## 산출물
- [확인됨] ws/src/cobot2_sim/cobot2_sim/real_advisor.py와 이 제어 history 기록 1개.

## 참고 자료
- [확인됨] 제어 지시문, 실물 적용 설계 메모 A, 맥 2차 최종 평가와 실물 제안 목록, v1.6 PPO ZIP과 같은 학습 run의 config.json.
- [확인됨] 시뮬 관찰·행동·힘 계산과 실물 grasp_geometry를 재사용했다. 외부 코드를 복사한 항목은 없다.

## 다른 파트 영향
- [확인됨] advisor에는 로봇 구동 호출이 없고 /pack·DB 인터페이스를 변경하지 않았다.

## 미해결 · 질문
- [확인됨] 힘은 실물 기준 힘이 시뮬 범위의 비율이 된 뒤 잔차를 더해 0~1로 자른다. 그 차이에 시뮬 상한과 3 N의 차를 곱하면 N 차이다. 근거는 approach_rule.py:90·94와 approach_grasp_env.py:386이다.
- [확인됨] 시뮬 옆 보정 양수는 BASE의 [cos(start_yaw), sin(start_yaw)] 방향이다. 실물 grip_offset_mm은 물건 yaw 기준 좌표다. 근거는 approach_rule.py:62와 grasp_geometry.py:164·234이다. 5번에서 실제 파지 축으로 투영하고 부호를 확인해야 한다.
- [확인됨] environment.py:259와 multi_item_scene.py:179의 MuJoCo 모델 생성은 인스턴스 생성 경로다. 새 모듈 import 1회에서 모델 열기를 패치로 차단해도 import가 성공했다. MuJoCo 파이썬 패키지는 시뮬 코드 재사용에 필요하다.
- [확인됨] 시뮬 reset은 첫 측정으로 시작 자세를 정하고 움직인 뒤 다시 측정한다. 최종 TCP는 실제 MuJoCo 값이고 손목 힘에는 오프셋·잡음이 들어간다. 근거는 approach_grasp_env.py:230·278·508·515다.
- [추정] 최종 측정 한 장만으로 첫 측정과 이동 후 TCP를 정확히 복원할 수 없는 것이 G1의 차이 원인이다. P004 추적의 16·17칸은 실제 TCP와 센터의 차이를 가상 시작 자세가 0으로 만들며, 19·20칸은 첫 측정과 다시 잰 yaw 차이, 27칸은 실제 폭과 명령 폭 차이, 29–31칸은 힘 오프셋·잡음 및 동역학에서 나온다.
- [확인됨] 기존 resolve_kind는 P001 같은 DB 식별자 대신 YAML의 상품명 키를 돌려줄 수 있다. 5번의 호출자는 P001–P007을 넘기도록 변환을 확인해야 한다. 근거는 perception_adapter.py:63과 robot.yaml:207이다.

## 다음 할 일
- [확인됨] 지시문 4번은 상품 P001–P007 각각 최소 5개 시드로 실제 reset 관찰과 advisor 관찰을 비교하고, 같은 행동의 원본 보정 변환을 검증하는 단계다. 단일 측정으로 복제할 수 없는 값은 사용자가 기준 변경을 결정할 때까지 일치로 처리하지 않는다.
- [확인됨] 5번 호출은 advise(product_id, measurement, model_path, config_path=None)이다. config_path는 선택 사항이며 기본값은 모델 run의 config.json이다. Advice.enabled가 참일 때만 offsets를 사용하고, 파지 높이와 옆 보정 부호를 실제 제어의 좌표와 안전 검사로 확인한다. build_observation(product_id, measurement, model_path, config_path=None)은 모델을 읽지 않는 관찰 검증 진입점이다.
