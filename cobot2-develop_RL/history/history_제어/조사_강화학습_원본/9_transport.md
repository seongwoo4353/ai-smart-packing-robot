# 운반·놓기 구간에 학습을 적용하는 범위

**권장 범위는 기존 동작 순서를 유지하면서, 상자 위에서 다시 관측한 뒤 놓기 목표와 밀기 동작의 작은 보정값을 고르는 것**이다. 운반 속도는 먼저 실물에서 낙하·흔들림을 측정해 안전한 고정값을 정한다. 3~4일 안에 전 구간을 연속 제어하는 정책까지 학습·검증하기는 어렵다. 기존 잡기 보정 계획은 그대로 두고, 여기서는 **잡기가 독립적으로 확인된 시점부터** 한 물건의 시행을 다룬다. 기존 계획도 동기 이동 명령이 끝나는 경유점 사이의 보정을 전제로 한다. [잡기 보정 계획](/tmp/claude-1000/-home-rokey-ws-cobot2-pjt-cobot2/501f4042-55f1-41a6-9d17-39f01914ec60/scratchpad/rl/8_plan.md), [로봇 이동 구현](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:201), [단계 실행기](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:16)

팀의 확정 물품은 현재 과자 4종이고, **원통은 이 답의 추가 시험 물체**로 취급한다. Phase 2 문서의 원통 목표와 보상 수치도 구현·실측값이 아니라 제안이다. [결정사항](/home/rokey/ws_cobot2_pjt/cobot2/docs/결정사항.md:13), [Phase 2 목표](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:565), [Phase 2 보상](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:662)

## 1. 현재 운반·놓기 동작과 학습 후보

아래의 “현재 값”은 **설정 또는 코드가 생성하는 명령값**이다. 실물에서 물체가 그 값대로 움직였다는 측정 결과는 아니다. 기본 경로는 `lift → table_hub → box_hub → pre_place → place → 열기 → retreat`이다. `table_hub`와 `box_hub`가 같으면 거점 이동은 생략된다. [동작 순서](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:11), [거점 조건](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:170)

| 구간 | 코드가 정한 값·방식 | 학습 후보와 판단 |
|---|---|---|
| **잡은 뒤 들기** | 처음 **20 mm를 20 mm/s**로 `movel`, 이후 계산된 `lift`까지 **50 mm/s**. [단계](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:136), [속도 설정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:48) | 물체별 초기 들기 속도·가속도 후보. 다만 RG2 폭 판정이 불안정하므로 지금은 영상으로 들린 상태와 흔들림을 확인하며 **고정 저속을 측정**하는 편이 낫다. 속도만 올려 시간이 줄어도 미끄러지면 손해다. [폭 확인 생략 경로](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:50) |
| **구역 간 이동** | `table_hub → box_hub`를 `movej`; 두 거점은 설정된 관절 자세. `movej/movejx` **30°/s, 30°/s²**. `movel`은 **50 mm/s, 50 mm/s²**. [거점](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:20), [속도](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:48), [실행](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:201) | 물체 종류별 속도 등급은 후보지만, **경로 자체·최대 속도·가속도는 규칙과 실물 안전 시험**으로 정한다. 흔들림이나 낙하를 관측하지 못한 채 시간 보상으로 속도를 학습시키면 위험하다. |
| **상자 위 접근** | `pre_place`는 가장 높은 장애물 위로 물체 바닥을 넘기고 **30 mm 여유**를 더해 계산한다. 이후 `movejx`로 접근하며 손목 방향은 놓는 자세에 맞춰 정한다. [계산](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/grasp_geometry.py:148), [자세](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/grasp_geometry.py:189), [여유 설정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:26) | 손목 영상의 **상자 테두리·이웃 물건과 목표 사이 오차**를 보고 `pre_place`의 작은 평면 보정이나 허용된 접근 방향을 선택할 만하다. 벽 통과 높이, 손가락 간섭, 도달성은 학습 대상이 아니라 안전 검사다. [계획 안전 검사](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:390) |
| **하강·놓기** | `place` 목표는 상자 좌표의 중심·yaw를 BASE로 변환해 만든다. 물체 바닥 기준 **2 mm 위**에서 여는 높이를 계산하며, 그 **20 mm 위**까지 보통 속도로 내려간다. 현재 `place_force.enabled: false`라 마지막은 **20 mm/s 위치제어**다. [목표 변환](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:291), [높이 계산](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/grasp_geometry.py:206), [설정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:48), [하강 단계](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:178) | **놓기 중심 Δx·Δy와 yaw의 작은 보정**이 첫 학습 후보. 해제 높이·시점은 종이 상자와 원통에서 중요하지만, 바닥 높이·그리퍼 손끝·열림 지연을 먼저 실측해야 한다. 그 전에는 2 mm를 학습 정답으로 간주할 수 없다. |
| **그리퍼 해제·후퇴** | `place_open_mm`까지 열고, 처음 **20 mm를 20 mm/s**로 수직 후퇴한 뒤 접근점까지 **50 mm/s**, 마지막에 `box_hub`로 이동한다. [단계](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:189), [설정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:54) | 해제 후 물체가 그리퍼에 따라오는지, 원통이 구르는지 확인하는 **재관측 시점**이 유용하다. 초기 후퇴는 손가락이 물체·이웃을 벗어나는 안전 동작으로 고정한다. |
| **밀어 맞추기: 조건부** | `tool_push` 계획과 `finger_push` 모드가 켜지면 **내려놓을 자리에서 해제한 뒤** 손가락을 오므려 밀 수 있다. 기본 모드는 `off`; `line`은 계획 거리에서 **2 mm 덜**, `force`는 접촉 판정을 쓴다. 상자 축과 BASE 축 차이는 **5° 이내**로 제한한다. [계획 분기](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:379), [모드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/finger_push.py:38), [밀기 단계](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/finger_push.py:107) | 놓은 뒤 오차를 측정해 **밀 방향·거리·실행 여부**를 고르는 것이 유망하다. 계획의 `push_axis_in_box`, `push_dir`, `push_distance_mm`를 기준으로 제한된 보정만 허용한다. 빈손 밀기·잡고 밀기 함수도 있으나 별도 경로이며, 11월 29일 기록에서는 실물 미확인이다. [계획 입력](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:86), [별도 밀기 경로](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:230), [시험 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:18) |

밀기 힘 **기본 5 N·최대 10 N**, 접촉 비율 **0.7**, 벽 앞 거리 **10 mm**, 거리 허용치 **5 mm**는 설정 파일에도 `[추정]`으로 적혀 있다. 특히 옆 밀기에서는 **바닥 마찰도 반력으로 읽혀** 접촉 힘 하나로 벽 도착을 판정할 수 없다. 힘을 정책 출력으로 삼기 전에 물체별 마찰, 종이 상자 찌그러짐, 벽 휨을 확인해야 한다. [밀기 설정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:68), [밀기 판정 설명](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/push.py:7), [로봇 판정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:323)

## 2. 모방학습: 사람의 **보정 결정**을 시연으로 남기기

[제안] 한 시연은 “사람이 전체 팔을 움직인 영상”보다 **기본 계획에 대해 사람이 승인한 보정과 그 결과**로 만든다. TP 직접교시로 안전한 접근·해제 자세를 찾고, 수동으로 `Δx, Δy, Δyaw` 또는 밀기 거리의 보정값을 입력한다. 성공한 궤적에서는 각 동기 명령의 **명령 전·완료 후 TCP 자세, 시작·종료 시각, 손목 RGB-D, 그리퍼 명령, 놓기 전후 물체 자세**를 기록한다. 사람이 중간에 멈춰 고쳤다면 “그 관측에서 고른 보정”을 별도 시연으로 남긴다. 실패 궤적도 평가·원인 분석에는 남기되, 승인되지 않은 값을 행동복제의 정답으로 섞지 않는다. 실행기 `on_step`은 명령 **직전**에 호출되므로 완료 후 상태를 얻으려면 반환 뒤 기록이 필요하다. [실행기](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:16), [기존 잡기 조사 원칙](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:57)

[제안] **입력**은 물체 종류·크기, 계획 놓기 중심·yaw, 카메라가 측정한 현재 중심·yaw와 신뢰도, 상자 벽·이웃까지의 여유, TCP 자세, 단계 이름이다. **출력**은 우선 `pre_place/place`에 일관되게 적용할 `Δx, Δy` 두 값으로 제한한다. 데이터를 충분히 모았을 때 yaw 또는 `tool_push`의 거리 보정을 별도 출력으로 추가한다. 수십 회 수준이라면 작은 회귀 모델이나 2층 MLP를 **0 보정·사람 보정값 중앙값 기준선**과 비교하는 편이 적절하다. 같은 물체 배치의 연속 프레임이 학습과 평가 양쪽에 들어가지 않도록 **배치 단위**로 분리한다. 학습 출력은 기존 `check_task`와 밀기 안전 검사 후에만 적용한다. [계획 자세·검사](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:390), [밀기 검사](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:422)

TP 직접교시나 수동 보정값 저장만으로는 모방학습을 **수행한 것**이 아니다. 시연 입력에서 보정 출력을 예측하도록 모델을 학습하고, 보류 배치에서 규칙 경로와 비교해야 그렇게 보고할 수 있다.

## 3. 강화학습: 재관측 뒤 제한된 결정

[제안] 한 물건의 에피소드를 **잡힘 확인 후부터 놓기·후퇴·검증 완료까지**로 둔다. 행동은 고속 서보 명령이 아니라 동기 명령 **사이**의 제한된 결정이다: ① 상자 위에서 `Δx, Δy` 또는 보류, ② 놓고 후퇴한 뒤 관측하여 허용된 방향·거리의 한 번 밀기 또는 완료. 두산 래퍼는 `movej/movejx/movel` 호출 결과를 받은 뒤 다음 단계로 간다. Phase 2 문서의 **10 Hz 연속 정책**은 현재 실행 방식에 바로 대응하지 않는 설계안이다. [로봇 이동](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:236), [Phase 2 시간 가정](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:584)

관측은 실물 정책이 얻을 수 있는 **계획 목표, TCP 자세, 물체·상자·이웃의 카메라 추정 자세, 직전 행동과 경과 시간**으로 제한한다. 놓기 전에는 손목 D435i로 목표와 장애물의 상대 위치를 재고, 해제·초기 후퇴 뒤 **같은 보정 좌표계에서 다시 촬영**해 위치 오차를 구한다. [추정] 손목이 상자 내부를 가리거나 물체 위쪽만 보이면 고정 상자 위 카메라가 더 적합할 수 있다. 기존 제안서도 고정 웹캠을 통한 전후 사진 측정을 **제안**했으며 설치·정확도 검증 결과로 읽으면 안 된다. [카메라 제안](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/제안_상자웹캠_놓기확인.md:23), [전후 비교](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/제안_상자웹캠_놓기확인.md:31)

[제안] 보상은 **실제 경과 시간**의 작은 벌점, 놓은 중심·yaw 오차의 벌점, 이웃 물건의 이동·손상 벌점, 목표 영역에 안정적으로 놓고 그리퍼가 빠진 **종단 성공 보너스**로 둔다. 낙하·상자 벽 충돌·이웃 전도·안전 정지는 큰 벌점과 즉시 종료로 둔다. 먼저 `안전 통과와 낙하 0 → 놓기 성공 → 위치 오차 → 시간` 순으로 평가하고, 성공 시행 사이에서만 시간을 비교해야 빠른 실패를 선호하지 않는다. Phase 2 문서의 \(R_p=10\), 오차 5 mm·3° 등은 **[제안] 계수**이며 현재 보상으로 측정된 값이 아니다. [보상식·계수](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:662)

종료 이유는 `성공`, `낙하`, `충돌·손상`, `위치 오차 초과`, `카메라 관측 실패`, `시간 초과`, `사람 안전 정지`로 나눠 기록한다. **실물 RL은 이번 3~4일의 주력 경로로 권하지 않는다.** 매 시행의 안전한 초기 배치 복구와 독립 보상 측정이 필요하고, 현재 그리퍼 폭을 못 읽으면 잡힘 확인 자체가 생략된다. 실물에서는 소수의 **고정 보정 후보 비교**로 시작하되, 그것을 다단계 RL 성과라고 부르지 않는다. [폭 판정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:50), [실물 시험의 폭 문제](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:75)

**MuJoCo는 보정 행동·보상·종료·리셋을 시험하는 장소**로 적합하다. [추정] 과자 종이 상자의 변형, RG2 손끝 마찰, 놓는 순간 미끄러짐, 바닥·상자 벽 접촉을 짧은 일정에 맞춰 보정하기 어렵다. 원통의 구름은 더욱 민감하다. 따라서 가상 성공률은 실물 성공률과 분리하고, 실물 전이는 낮은 속도의 제한된 보정만 시험한다. 물체를 쥔 채 빠르게 운반하는 정책은 정확한 미끄러짐 관측·접촉 모델이 마련된 뒤의 과제다. [기존 조사: 시뮬레이션 한계](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:179)

## 4. 관련 연구와 적용 한계

아래 **[원문확인]은 저자가 공개한 논문 페이지의 초록을 직접 확인**했다는 뜻이다. 본문의 실험 조건까지 검증했다는 표시는 아니다. 수치는 서로 다른 로봇·과제의 결과이므로 이 프로젝트 예상 성능으로 환산하지 않는다.

| 사례 | 확인한 내용과 이 프로젝트에 주는 점 |
|---|---|
| [Compact Multi-Object Placement Using Adjacency-Aware RL, 2024](https://arxiv.org/abs/2404.10632) **[원문확인: 초록]** | 두 손가락 그리퍼의 **이웃 물체·손가락 크기 제약**을 고려해 촘촘한 놓기 동작을 학습했다. 상자 안 목표 오차만 줄이면 이웃 충돌이 늘 수 있다는 근거다. |
| [From Imitation to Refinement: ResiP, 2024](https://arxiv.org/abs/2407.16677) **[원문확인: 초록]** | 행동복제 궤적 위에 닫힌고리 residual RL 보정을 얹는다. 시연 기반 기본 경로와 놓기 직전 **작은 보정**의 역할을 나누는 참고 사례다. |
| [Time-Optimized Trajectory Planning with Object Contacts, 2024](https://arxiv.org/abs/2410.06295) **[원문확인: 초록]** | 미끄러짐·접촉 제약 아래 운반 시간을 최적화한다. **학습 논문은 아니며**, 속도 최적화 전에 파지 유지 조건을 측정해야 함을 보여 준다. 실험은 초록상 시뮬레이션 사례다. |
| [Dynamic Object Goal Pushing with Constrained RL, 2025](https://arxiv.org/abs/2502.01546) **[원문확인: 초록]** | 물체 자세만 관측하며 밀 위치·방향을 반응적으로 고른다. 상자 안 **놓은 뒤 재관측 → 제한된 밀기**와 닮았지만, 플랫폼은 이동 매니퓰레이터다. |
| [Push-Placement, 2026](https://arxiv.org/abs/2602.13849) **[원문확인: 초록]** | 잡은 물체로 다른 물체를 밀며 놓는 복합 동작을 PyBullet에서 평가했다. 우리 코드의 `push_place_steps`와 개념상 관련되지만 **실물 검증이나 학습 성과의 근거는 아니다**. |
| [Hybrid Residual RL for Robotic Book Insertion, 2026](https://arxiv.org/abs/2609.19962) **[원문확인: 초록]** | 기본 삽입 제어에 제한된 residual PPO와 **해제 시점 결정**을 더했다. 좁은 상자 자리의 마지막 접근·놓기에 참고할 수 있지만, 책장 삽입의 접촉 조건은 과자 놓기와 다르다. |

## 5. 놓기 성공과 위치 오차를 재는 절차

[제안] 계획의 `place_center_box_mm`·`yaw_in_box_deg`를 기준으로, 놓기 직전의 빈 자리 영상과 **그리퍼가 후퇴한 뒤**의 영상을 짝지어 저장한다. 상자 테두리의 기준점으로 카메라 좌표를 상자 좌표로 맞춘 뒤 새 물체의 **바닥면 중심** \((\hat x,\hat y)\), yaw \(\hat\psi\)를 측정한다. 위치 오차는 \(e_{xy}=\sqrt{(\hat x-x_g)^2+(\hat y-y_g)^2}\), 각 오차는 과자 상자의 180° 대칭이나 원통의 회전 대칭을 반영한 최소 각 차로 보고한다. 가려져 측정할 수 없으면 **성공으로 대체하지 말고 `측정 불가`**로 남긴다. [계획의 목표 필드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:65), [Phase 2 대칭 각·허용 오차](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:671)

성공 판정은 **목표 영역 안**, **물체가 바닥 또는 의도한 받침 위에 안정**, **이웃 물건이 허용 범위를 넘어 이동하지 않음**, **눈에 보이는 손상·낙하 없음**, **그리퍼 후퇴 완료**를 함께 요구한다. 5 mm·3°는 Phase 2 문서의 제안값이므로 카메라 보정 오차를 먼저 자와 기준 물체로 재고 허용치를 정한다. 밀기 전 오차와 밀기 후 오차를 **각각** 기록하면 밀기가 실제 개선했는지도 판단할 수 있다. 손목 영상에서 상자 벽 때문에 바닥면 중심을 못 보면 고정 카메라나 사람의 눈금 측정을 보조 판정으로 쓴다. [성공 조건 제안](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:663), [고정 카메라 제안의 측정 한계](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/제안_상자웹캠_놓기확인.md:43)

## 6. 잡기 계획과 합친 우선순위·3~4일 범위

| 순서 | 이번 일정에 넣을 일 | 통과하지 못하면 |
|---|---|---|
| **1일차: 판정과 기준선** | 기존 잡기 계획의 RG2 폭 진단을 진행하면서, 잡힘·놓기 성공을 **영상/사람으로 독립 판정**한다. 상자 좌표와 카메라 보정 오차, 빈손 경로·후퇴 간섭을 확인한다. 규칙 경로의 물건별 시간·위치 오차·실패 이유를 기록한다. | 잡힘 확인이 불명확하면 운반·놓기 학습 시행을 시작하지 않는다. |
| **2일차: 사람 시연·모방학습** | 과자 상자 하나에서 TP 또는 수동 입력으로 **놓기 Δx·Δy**를 승인한 시연을 모으고 작은 회귀 모델을 학습한다. [추정] 안전하게 20회 안팎을 모을 수 있으면 보류 배치에서 0 보정과 비교한다. | 표본이 적으면 시연 기록·수동 보정 재현까지만 보고한다. 원통은 별도 시험으로 분리한다. |
| **3일차: 놓기 재관측·밀기** | 놓기 전후 중심과 이웃 이동을 재고, `tool_push`가 필요한 자리에서 **`line` 모드의 정해진 거리**를 낮은 속도로 시험한다. 측정된 오차에 따른 밀기 실행 여부만 제한적으로 비교한다. | 벽 휨·손가락 간섭·가림이 있으면 밀기를 제외하고 놓기 오차만 평가한다. |
| **4일차: 같은 배치 비교** | 규칙 / 사람 보정 / 학습 보정을 같은 시작 배치에서 번갈아 시험하고, 성공률과 시행 수, 오차 중앙값, 낙하·손상, 사이클 시간을 함께 보고한다. 여유가 있으면 MuJoCo의 **단순화한 놓기 보정**을 별도 시뮬레이션 결과로 제시한다. | 실물 RL·전 구간 속도 RL·이미지 기반 대형 정책·복잡한 RG2 접촉 모델은 이번 결과에 포함하지 않는다. |

이 순서는 기존 **잡기 판정 문제**가 운반 실험의 시작 조건이기 때문이다. 11월 29일 실물 기록에는 오레오 상자 투입 4회와 빼빼로 잡기 실패 9회가 함께 있다. 오레오의 “상자에 넣음”을 곧바로 **목표 위치 오차가 검증된 성공**으로 해석해서는 안 된다. 또한 `finger_push`는 기본 `off`이며 손목 영상 보정과 함께 쓰는 경로가 현재 `UNSUPPORTED`이므로, 두 기능을 결합했다는 결과를 미리 전제할 수 없다. [실물 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:27), [밀기 기본 모드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/finger_push.py:38), [영상·밀기 제한](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:379)

**주요 위험**은 잘못된 잡힘·놓기 보상을 학습하는 것, 종이 상자를 해제·밀기 중 찌그러뜨리는 것, 원통이 후퇴 뒤 구르는 것, 상자 테두리나 이웃 물체에 손가락이 닿는 것이다. 보정된 자세는 기존 작업 범위·도달성 검사 안에서만 실행하고, 실물 시험에서는 TP 조작자의 정지 권한과 저속 경로를 유지해야 한다. 특히 힘 밀기 설정은 실측 전 추정값이며, 현재 위치제어 놓기 경로와 구분해 기록한다. [작업 범위](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:38), [안전 검사](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:390), [밀기 추정값](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:68)

**확인 범위:** 파일 수정·빌드·로봇 실행은 하지 않았다. 현재 폴더에 `.git`이 없어 허용된 `git status`·`git log`도 저장소 상태를 반환하지 못했으므로, 분석 기준 커밋은 확인하지 못했다.