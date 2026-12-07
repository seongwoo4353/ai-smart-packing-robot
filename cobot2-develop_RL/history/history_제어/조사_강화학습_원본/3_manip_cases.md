## 주제 3: 잡기·적재 연구 사례 10개

**읽는 기준:** 성공률은 논문마다 ‘물체 하나 놓기’, ‘상자 전체 포장’, ‘조립 완료’처럼 판정 단위가 다릅니다. 아래 수치는 서로 직접 비교할 수 없습니다. 로봇·그리퍼나 성공률을 원문에서 확인하지 못한 항목은 **미확인**으로 적었습니다. [원문확인]은 논문 원문 또는 연구팀 원문을 직접 연 경우입니다.

현재 프로젝트는 M0609·RG2를 쓰고, 거점 이동과 물체 근처 수직 이동을 두산 위치 제어로 실행합니다. 물건별 파지력은 고정 설정값이며, 밀기 동작은 조건부이거나 미지원으로 기록돼 있습니다. 따라서 **전체 동작을 새로 학습하는 사례보다, 놓기 위치·마지막 접근·밀기·파지력을 작게 조정하는 사례**가 직접적인 참고 대상입니다. 근거: [결정사항.md](/home/rokey/ws_cobot2_pjt/cobot2/docs/결정사항.md:10), [robot_control README](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/README.md:32), [robot.yaml](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:211), [인터페이스.md](/home/rokey/ws_cobot2_pjt/cobot2/docs/인터페이스.md:88).

1. **[HERB: Human-augmented Efficient RL for Bin-packing](https://arxiv.org/html/2504.16595v2), 2025 [원문확인] — IL+RL.** 로봇·그리퍼: 실물 포장 시스템 시연, 기종은 확인 범위에서 미확인. 상자 높이맵과 다음 물체의 위쪽 투영을 보고 놓을 **x·y·평면 회전**을 고릅니다. 사람의 적재 순서 시연을 RL 탐색과 결합했습니다. 실물 적용 가능성을 시연했지만 **87.83%는 평가 환경의 포장 에피소드 성공률**입니다. 가져올 점: 기존 적재 순서를 시연으로 정하고, 학습은 놓기 후보 선택에 한정. [원문 근거](https://arxiv.org/html/2504.16595v2).

2. **[From Imitation to Refinement: Residual RL for Precise Assembly](https://arxiv.org/html/2407.16677v4), 2024 [원문확인] — IL+RL.** Franka Panda·평행 그리퍼. 시연을 복제한 기본 정책의 말단 자세·그리퍼 명령에 RL 보정 행동을 더합니다. 시뮬레이션 학습 후 실물로 옮겼으며, *one_leg* 조립의 **98%는 시뮬레이션**, 실물의 해당 비교는 **20~30%에서 50~60%**로 개선됐습니다. 가져올 점: `movel` 접근·놓기 끝부분의 작은 위치 보정이라는 설계 근거. 적재 성공률로 인용하면 안 됩니다. [원문 근거](https://arxiv.org/html/2407.16677v4).

3. **[When, Where, and What to Correct](https://arxiv.org/html/2610.37547v1), 2026 [원문확인] — IL+RL.** 7관절 실물 로봇, 그리퍼 형식 미확인. 영상·관절 상태와 기본 정책 행동을 관측하고, 사람이 개입한 구간에서만 작은 관절 보정을 RL로 배웁니다. 트레이 맞춤·컵 쌓기 등 세 작업의 평균 실물 성공률이 **33.3%→75.0%**였습니다. 가져올 점: 상자 입구와 최종 놓기 구간에만 보정을 켜는 방식. [원문 근거](https://arxiv.org/html/2610.37547v1).

4. **[Gripper-Aware Automatic Dense Packing of Irregular Objects](https://arxiv.org/html/2609.22062v1), 2026 [원문확인] — 학습 방식: 비학습 최적화.** Franka Panda·연성 평행 그리퍼·손목 힘 센서. 물체와 그리퍼의 점유 공간, 상자 높이맵을 보고 놓기 자세를 탐색합니다. 접촉 시 하강을 멈추고 **놓은 뒤 옆으로 밀어 빈틈을 줄입니다**. 실물 전체 포장 성공 **14/15**. 가져올 점: RG2 손가락 공간을 먼저 확보하고, 놓은 뒤 제한된 밀기를 별도 단계로 검증. 학습 적용 사례로 주장할 논문은 아닙니다. [원문 근거](https://arxiv.org/html/2609.22062v1).

5. **[RoboPack: Learning Tactile-Informed Dynamics Models for Dense Packing](https://arxiv.org/html/2407.01418v1), 2024 [원문확인] — 실물 데이터로 동역학 모델 학습+예측 제어.** 실물 로봇·Soft-Bubble 촉각 도구; 평행 파지는 아닙니다. 영상·촉각 이력으로 물체의 움직임과 변형을 예측해 밀기·삽입 행동을 고릅니다. 촘촘한 트레이 적재 성공은 학습 물체 **12/15**, 새 물체 **10/15**입니다. 가져올 점: 밀기 전후 재관측과 ‘공간이 실제로 생겼는지’ 판정. RG2에 촉각 센서가 없으므로 방법을 그대로 이식할 수는 없습니다. [원문 근거](https://arxiv.org/html/2407.01418v1).

6. **[Learning Force-Regulated Robotic Manipulation with a Low-Cost Tactile-Force-Controlled Gripper](https://arxiv.org/html/2602.10013v2), 2026 [원문확인] — IL 기반 힘 정책.** Franka·촉각식 평행 그리퍼. 손목 영상과 손가락 촉각을 보고 팔 자세와 별도로 파지력을 빠르게 조절합니다. 실물 작업에서 RETAF의 평균 안정 파지율은 **힘 제어 59.4%, 위치 제어 36.1%**로 보고됩니다. 가져올 점: 과자 포장의 파지력을 물체별로 평가할 근거. 이 수치는 RG2에서 재현된 결과가 아닙니다. [원문 근거](https://arxiv.org/html/2602.10013v2).

7. **[Pick-and-place Manipulation Across Grippers Without Retraining](https://arxiv.org/abs/2502.15613), 2025 [원문확인] — IL+추론 시 최적화.** Franka Panda에서 Robotiq 2F-85 등을 포함한 여섯 그리퍼 구성을 시험했습니다. 시연으로 행동을 배우고, 실행 때 TCP 오프셋·턱 폭 제약에 맞춰 궤적을 조정합니다. 실물 평가의 그리퍼 간 평균 작업 성공률 **93.3%**; 시뮬레이션→실물 전이 수치는 확인되지 않았습니다. 가져올 점: 학습 행동보다 먼저 **RG2 손끝 오프셋과 턱 폭**을 정확히 반영. [원문 근거](https://arxiv.org/abs/2502.15613).

8. **[GOPT: Generalizable Online 3D Bin Packing](https://arxiv.org/html/2409.05344v2), 2024 [원문확인] — RL.** KUKA·흡착 그리퍼. 물체 크기와 상자 높이맵의 빈 공간 후보를 보고 놓을 위치를 고릅니다. 시뮬레이션 학습 후 실물 시험에서 **여유 간격 0.7 cm**를 둔 20회 평균 공간 활용률은 **67.5%**; 여유를 없애면 **20회 중 2회 실패**했습니다. 가져올 점: 카메라 오차를 반영한 벽·물체 간격을 성공률과 함께 평가. [원문 근거](https://arxiv.org/html/2409.05344v2).

9. **[PPN-Pack: Placement Proposal Network for Efficient Robotic Bin Packing](https://kwpoon.github.io/collections/2024_PPN_Pack/PPN-Pack_Placement_Proposal_Network_for_Efficient_Robotic_Bin_Packing.pdf), 2024 [원문확인] — 지도학습; IL·RL은 아님.** NACHI MZ07·흡착컵. 물체와 상자의 높이맵에서 놓기 후보를 순위화합니다. 실물 적용을 보였고, 실물 계산 시간은 물체당 **1.6초→0.6초**; 성공률은 확인 범위에서 미보고입니다. 가져올 점: 기존 배치 계산의 후보 수만 줄이는 경량 학습 활용. [원문 근거](https://kwpoon.github.io/collections/2024_PPN_Pack/PPN-Pack_Placement_Proposal_Network_for_Efficient_Robotic_Bin_Packing.pdf).

10. **[STEP: Preference-Conditioned RL for Space-Time Efficient Online 3D Bin Packing](https://arxiv.org/html/2603.07800v1), 2026 [원문확인] — RL.** ABB IRB 2600·흡착컵. 물체 치수, 잡을 면, 예상 이동 시간을 보고 **다음 물체와 파지 면**을 고릅니다. 실물 시스템을 시험했으며 논문 요약의 성과는 적재 밀도 유지 조건에서 **작업 시간 44% 감소**입니다. 이 값은 잡기 성공률이 아닙니다. 가져올 점: 빼빼로·원통의 파지 방향 변경이 시간과 적재 공간에 주는 영향을 함께 기록. [원문 근거](https://arxiv.org/html/2603.07800v1).

**3~4일 적용 판단:** 목표 문장의 “모방학습+강화학습”을 가장 정확히 뒷받침하는 사례는 **HERB·ResiP·ARC**입니다. 팀 시연에서는 기존 두산 API 경로를 기준 행동으로 두고, 사람이 성공시킨 **파지·놓기 오프셋을 시연 데이터로 수집한 다음**, 제한된 오프셋만 RL로 조정하는 범위가 현실적입니다. 다만 실제 학습과 실물 개선을 완료하기 전에는 발표에서 **“IL+RL 적용 완료”가 아니라 “적용 설계·실험 중”**으로 구분해야 합니다. 현재 기록상 오레오는 4회 상자 투입, 빼빼로는 9회 파지 실패였으므로, 우선 평가할 대상은 빼빼로 파지 높이·폭·힘입니다. 근거: [제어 시험 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:28), [robot.yaml](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:218).