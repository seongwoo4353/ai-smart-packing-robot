# pick_test 잔차 RL advisor 연결

- 파트: 제어
- 작업자: ysm0066 (이전 세션 인계 기록 기준)
- 일시: 2026-12-03 12:59–13:09 KST
- 사용 AI: Codex (GPT-6)

## 목표

실물 연결 5번을 진행한다. `pick_test`에서 첫 측정과 근접 재측정으로 잔차 정책을 한 번 추론하고, 두 계획을 같은 측정값으로 비교한다.

## 한 일

- `source:=camera`에서 통과한 첫 `Measurement`를 물건별로 보존한다. `vision`의 `RefineResult`를 두 번째 `Measurement`로 전달한다. `robot.yaml` 상품 별칭으로 빼빼로·오레오·마이쮸를 각각 `P001`·`P002`·`P003`으로 연결했다.
- 명시적으로 `residual:=on`을 줄 때만 advisor를 불러온다. 모델·의존성·관찰 문제로 advisor를 쓸 수 없으면 사유와 함께 근접 재측정 후 만든 규칙 계획을 사용한다. 근접 재측정 또는 자세 검사 실패는 해당 물건의 실행 실패로 처리한다.
- 옆 보정은 부호 있는 모델 방향을 실물 파지 축에 투영한다. 깊이는 벌림 폭과 실제 닫힘 목표 폭의 손끝 길이를 사용해 다시 제한한다. 힘은 현재 계획의 기준 힘 ±30%와 RG2 범위를 함께 적용한다. 기울기는 실물 정책에서 0이다.
- 집을 때 바뀐 TCP를 놓기 자세에도 반영해 물건의 목표 위치와 바닥 여유를 유지한다. 새 자세로 동작 단계를 다시 만들고, 기존 6자세 안전 검사와 역기구학 검사로 보정 후 계획을 확인한다.
- `residual_preview:=true`와 `dry_run:=true`를 함께 주면 관찰 및 근접 촬영을 수행한다. 같은 촬영에서 규칙·보정 파지 XYZ·힘, 원본·제한 후 보정과 관찰 37칸을 로그로 남긴다. 이 모드는 그리퍼를 벌리고 촬영 후 홈으로 돌아간다. 파지·적재 단계는 실행하지 않는다.

## 결정한 것

- [확인됨] 기본값은 `residual:=off`다. 실제 첫 측정이 있는 카메라 경로와 근접 촬영이 켜져 있어야 `on`을 사용할 수 있다. `/pack` 호출은 기본값을 사용한다.
- [구현 선택] 실물·시뮬의 기준 깊이가 달라지는 높이 33 mm 초과에서는 모델의 깊이 명령을 제외한다. 오레오도 닫힘 폭 기준의 손끝 여유와 깊이 상한은 적용한다.
- [확인됨] 첫 시험에서 벌림 폭 기준 TCP의 손끝은 통과해도 닫힘 폭 기준 손끝이 작업대보다 낮을 수 있었다. 보정 계획은 더 긴 손끝 기준으로 파지 Z를 올린다. 이때 합성 입력의 Z 변화는 모델이 낸 잔차보다 클 수 있다.
- [확인됨] `.git` 안에 메타데이터가 없어 브랜치를 확인하지 못했다. 작업 전 백업과 `ws/src` 대조 결과 이전 3·4번의 파일 2개와 이번 5번의 코드·시험 파일 4개가 다르다.

## 산출물

- `ws/src/robot_control/robot_control/pick_test.py` — 측정 전달, ROS 파라미터, 촬영 비교와 실행 연결
- `ws/src/robot_control/robot_control/pick_residual.py` — 상품 매핑, 추론과 파지·놓기 자세 보정
- `ws/src/robot_control/config/robot.yaml` — 기본 모델 경로. 상대 경로는 실행 디렉터리 기준
- `ws/src/cobot2_sim/tests/test_pick_residual.py` — 비교 모드, 두 측정 연결, 부호·높이·힘 제한과 실패 처리
- 제어 기능 및 잔차 연결 시험 170개 통과. 기존 제어 기능 164개와 신규 시험 6개다. ROS lint·저작권 템플릿 시험 3개는 이 실행에서 제외했다.
- 전체 시뮬 pytest는 `MUJOCO_GL=egl`로 75개 및 하위 시험 13개를 통과했다. 기본 렌더러로 실행했을 때는 초기화 중 중단됐다. 첫 EGL 실행은 오레오의 기존 Z를 기대한 시험에서 실패했다. 모델 깊이 차단과 실물 안전 높이 조정을 각각 검사하도록 수정했다.
- 실제 PPO ZIP을 `yolo` 환경에서 합성 측정으로 시험했다. 기존 파지 대비 `(ΔX, ΔY, ΔZ)`와 새 힘은 빼빼로 `(0, −0.397, +13.197) mm`, `8.000 N`, 오레오 `(0, −0.428, +11.016) mm`, `5.737 N`, 마이쮸 `(0, −0.324, +5.226) mm`, `6.965 N`이다. 이는 계산 및 정적 안전 검사 결과다.

## 참고 자료

- [Codex 지시문](2026-12-03_Codex지시문_real_advisor.md), [실물 연결 설계 메모](2026-12-03_설계메모_A_실물잔차RL_advisor.md), [이전 세션 인계](2026-12-03_1245_Codex_잔차RL_세션정리.md)
- 기존 `cobot2_sim.real_advisor`, `camera_scan`, `vision_refine`, `grasp_geometry`, `dsr_safe`를 재사용했다. 새 외부 코드는 가져오지 않았다.

## 다른 파트 영향

- 제어 `pick_test`에 시험용 ROS 파라미터 3개를 추가했다. 팀 ROS 메시지와 DB 인터페이스 변경은 없다.

## 미해결 · 질문

- `colcon build`, 실제 카메라의 관찰 37칸 분포 및 두산 역기구학, 그리퍼 손끝 실측 및 실물 집기는 확인하지 않았다.
- `cobot2_sim`은 ROS 패키지가 아니어서 현재는 소스 디렉터리를 `PYTHONPATH`에 넣는다. 빌드 대상은 `robot_control`이다.

## 다음 할 일

- 사용자가 기존 두산·카메라 환경을 준비한 뒤 저장소 루트에서 아래 명령으로 첫 비교를 실행한다. 같은 촬영에서 출력되는 `[잔차 RL off]`와 `[잔차 RL on]`, 최종 도달 가능 검사 결과를 확인한다.

```bash
cd ws
colcon build --packages-select robot_control
source install/setup.bash
cd ..
PYTHONPATH="$PWD/ws/src/cobot2_sim${PYTHONPATH:+:$PYTHONPATH}" \
  ~/.venvs/yolo/bin/python -m robot_control.pick_test --ros-args \
  -p source:=camera -p vision:=on -p item:=pepero -p gripper_mode:=modbus \
  -p residual:=on -p dry_run:=true -p residual_preview:=true
```

- 실물 파지 비교는 촬영 모드에서 자세와 손끝 여유를 확인한 뒤 진행한다.
- 공유 Git 작업본에 이전 세션의 `real_advisor.py`와 시험이 있는지 확인한다. 이번 파일과 기록을 기능 브랜치에서 커밋한 뒤 `develop` 대상 PR로 공유한다.

```bash
git add ws/src/robot_control/robot_control/pick_test.py \
  ws/src/robot_control/robot_control/pick_residual.py \
  ws/src/robot_control/config/robot.yaml \
  ws/src/cobot2_sim/tests/test_pick_residual.py \
  history/history_제어/2026-12-03_1259_Codex_잔차RL_pick_test_연결.md
git commit -m "robot-control: pick_test에 잔차 RL 파지 advisor 연결"
git push origin HEAD
```
