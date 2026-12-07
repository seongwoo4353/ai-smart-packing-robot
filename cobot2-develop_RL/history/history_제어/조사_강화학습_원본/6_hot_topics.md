# 주제 B — 2025년 말~2026년 로봇 조작의 화두

**읽는 기준.** 학회 프로그램은 연구 주제가 발표됐다는 근거이고, 기업 발표의 성능 수치는 해당 기업이 보고한 결과다. 둘 다 M0609·RG2에서 같은 성능이 난다는 뜻은 아니다. 아래 **[원문확인]**은 논문·공식 발표 본문을 확인했다는 뜻이고, **[요약만]**은 프로그램·제품 소개 수준까지 확인했다는 뜻이다.

학회 흐름은 한 가지 모델로 수렴하지 않는다. [CoRL 2025 프로그램](https://2025.corl.org/program/main-conference)에는 확산 정책의 RL 개선, 세계 모델, 사람 영상 모방이 함께 실렸고, [RSS 2026 채택 논문 목록](https://roboticsconference.org/2026/program/papers/)은 *World Models & Memory*, *Imitation learning*, *RL*, 촉각·힘 제어를 별도 주제로 다룬다. [ICRA 2026 대회 안내](https://2026.ieee-icra.org/program/competitions/)에도 실제 환경 학습, VLM·VLA, 세계 모델 트랙이 있다. 다만 **CoRL 2026 채택 논문 페이지는 링크만 확인되고 본문 목록은 열람되지 않아**, 특정 논문의 채택 여부를 여기서 주장하지 않는다. [요약만: CoRL 2026 공식 안내](https://2026.corl.org/), [채택 논문 페이지](https://2026.corl.org/program/accepted-papers).

## 1. VLA를 시연으로 익힌 뒤 RL로 다듬기 — **참고만**

**정의:** 영상·언어·로봇 상태에서 행동을 내는 VLA를 시연 데이터로 학습하고, 실행 결과의 보상으로 정책을 더 조정한다. **사례 ①** Physical Intelligence의 π₀.₅는 낯선 환경으로의 일반화를 목표로 했고, 후속 π*₀.₆은 시연·사람의 교정·자율 실행 결과를 결합한 *Recap*으로 실제 작업의 성공률과 처리량 개선을 보고했다. 이는 π₀.₆ **모델 자체를 개선한 RL**이다. [원문확인: π₀.₅](https://www.pi.website/blog/pi05), [π*₀.₆](https://www.pi.website/blog/pistar06). **사례 ②** NVIDIA는 GR00T N1.6을 휴머노이드용 VLA로 공개했고, 2026년에는 GR00T N1.7 및 차세대 N2를 발표·예고했다. [원문확인: N1.6](https://research.nvidia.com/labs/gear/gr00t-n1_6/), [요약만: NVIDIA 발표](https://investor.nvidia.com/news/press-release-details/2026/NVIDIA-Expands-Open-Model-Families-to-Power-the-Next-Wave-of-Agentic-Physical-and-Healthcare-AI/default.aspx).

**우리 관계:** 팀의 STT→LLM→계획→두산 API는 VLA가 아니다. 따라서 발표에서 “VLA+RL을 구현했다”고 연결하면 부정확하다. 빌려올 원리는 **기존 성공 동작을 출발점으로 삼고 실행 실패를 학습 신호로 쓰는 순서**다. 실제 제어는 `movej`·`movel` 기반이다([robot.py](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:202), [robot.py](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:248)).

## 2. 실물 RL과 작은 행동 보정 — **조건부로 쓸 수 있음**

**정의:** 시뮬레이션 점수에만 기대지 않고 실제 로봇의 성공·실패로 정책을 개선하되, 이미 작동하는 행동의 제한된 변수부터 조정한다. **사례 ①** π*₀.₆은 로봇의 추가 실행 데이터와 교정을 이용한 작업별 개선을 보고했다. [원문확인](https://www.pi.website/blog/pistar06). **사례 ②** Physical Intelligence의 2026년 *RL Token* 연구는 VLA의 표현에 작은 actor–critic 부분을 붙여 온라인 RL을 효율화한다. 이는 **VLA 내부 구조를 전제로 한 방법**이다. [원문확인: 연구 원문](https://www.pi.website/download/rlt.pdf).

**우리 관계:** 적용 가능한 것은 큰 모델이 아니라 **파지 접근 또는 놓기 끝점의 작은 오프셋**이라는 실험 단위다. 시연에서 그 오프셋을 배우고, 이후 성공·실패 보상으로 같은 변수만 개선하면 IL+RL의 범위를 분명히 말할 수 있다. 단, 현재 그리퍼 폭 검사 경로는 예상 폭과 달라도 `warn` 설정에서 진행하므로, 폭 읽기와 독립적인 잡기 성공 판정이 먼저 필요하다([executor.py](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:52), [executor.py](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:60)). **보정값을 수동 조절한 것만으로 RL이라고 부를 수는 없다.**

## 3. 사람 개입과 실패 회수 — **쓸 수 있음**

**정의:** 로봇이 막히는 순간 사람이 교정하고, 그때 생긴 관측·행동·결과를 다음 학습에 넣는다. **사례 ①** π*₀.₆의 Recap은 원격 조작자가 실패 직전 행동에 개입하는 자료와 자율 실행 보상을 함께 사용한다. [원문확인](https://www.pi.website/blog/pistar06). **사례 ②** LeRobot v0.6.0은 실행 기록을 다시 학습 데이터로 연결하는 도구와 DAgger 방식의 사람 교정 흐름을 소개했다. [원문확인: 공식 릴리스](https://huggingface.co/blog/lerobot-release-v060).

**우리 관계:** 빼빼로 파지가 실패하면 사람이 안전한 파지점·폭·힘을 지정하고, **실패 당시 영상과 수정값**을 남기는 방식은 바로 활용할 수 있다. 그 기록을 실제 모방학습에 넣었다면 “사람 개입 학습”이라고 말할 수 있다. 기록만 모았다면 “교정 데이터 수집”이라고 구분해야 한다.

## 4. 세계 모델과 행동 전 결과 예측 — **참고만**

**정의:** 행동 뒤 장면이 어떻게 변할지 예측해 정책 학습·평가·선택에 사용한다. **사례 ①** RSS 2026에는 *Self-Improving Robot Policy with Compositional World Model*과 *Interactive World Simulator for Robot Policy Training and Evaluation*이 채택 논문 목록에 있다. 여기서는 **제목·세션만 확인**했다. [요약만](https://roboticsconference.org/2026/program/papers/). **사례 ②** NVIDIA는 Cosmos Predict·Transfer를 합성 데이터 생성과 시뮬레이션 평가에 연결했고, GR00T 2도 Cosmos 기반 세계 행동 모델로 소개했다. [요약만: 공식 발표](https://nvidianews.nvidia.com/news/nvidia-releases-new-physical-ai-models-as-global-partners-unveil-next-generation-robots), [GR00T 2 소개](https://blogs.nvidia.com/blog/robotics-simulation-advancements-corl/).

**우리 관계:** 3~4일 안에 과자·상자 접촉을 예측하는 세계 모델을 만들기보다, D435i로 **놓기 전후를 다시 관측하고 계획 좌표와 결과를 비교**하는 것이 이 시스템의 실용적 대응이다. 세계 모델을 사용했다고 표현해서는 안 된다.

## 5. 사람 영상·대규모 데이터와 규모 법칙 — **참고만**

**정의:** 로봇 시연만으로 부족한 장면과 동작을 사람 영상·여러 로봇 데이터로 보완하고, 데이터 양에 따른 전이를 측정한다. **사례 ①** Physical Intelligence는 사람의 3D 손 위치를 행동으로 취급해 로봇 자료와 함께 학습했고, 사람 영상에서 로봇 과제로의 전이를 연구했다. [원문확인](https://www.pi.website/research/human_to_robot). **사례 ②** Figure는 Helix 2.5에서 사람 행동 데이터 양을 달리하며 *다음 로봇 행동 예측 손실*의 변화를 보고했다. 이것은 회사가 보고한 **예측 손실의 규모 관계**이며, 우리 과자 파지 성공률의 법칙은 아니다. [원문확인: Figure 발표](https://www.figure.ai/news/helix-2-5-zero-shot-30-home-generalization).

**우리 관계:** 손으로 과자를 집는 영상은 파지 후보를 생각하는 참고 자료가 될 수 있다. 그것만으로 M0609의 관절 명령이나 RG2 폭 명령을 바로 학습할 수는 없다. 팀에는 같은 카메라·같은 물건에서 얻은 **로봇 관측–명령–결과**가 우선이다.

## 6. 촉각·힘과 접촉을 읽는 제어 — **현재는 참고만**

**정의:** 영상에서 보이지 않는 미끄러짐·접촉·눌림을 촉각 또는 힘 신호로 감지하고 파지·삽입 동작을 바꾼다. **사례 ①·②** RSS 2026 채택 목록의 *TactAlign*은 사람과 로봇 사이 촉각 정렬을, *Force Policy*는 접촉이 많은 작업의 힘·위치 혼합 정책을 제목과 세션에서 다룬다. 이 두 논문의 실험 성능은 여기서 확인하지 않았다. [요약만: 공식 채택 목록](https://roboticsconference.org/2026/program/papers/).

**우리 관계:** RG2의 설정 힘은 **측정된 접촉력**과 같지 않다. 현재 폭 읽기와 파지 판정도 미해결이므로 “촉각 피드백 제어”는 구현 범위 밖이다. 지금은 물건별 설정 힘과 파손·낙하 결과를 기록해 비교하는 수준이 맞다([executor.py](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:52), [제어 시험 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:33)).

**발표에서 연결할 핵심:** 2026년의 큰 흐름은 “더 큰 VLA”만이 아니라 **시연 → 실행 → 실패 판정 → 사람 교정 또는 RL 개선**의 반복이다. 이 팀은 그중 **M0609 위치 제어 위의 작은 보정**을 검증 대상으로 삼을 수 있다. LeRobot은 기록·학습 도구 후보지만 M0609·RG2 연결과 실물 성능은 별도 확인이 필요하다. 현재 팀 문서의 학습 트랙에는 YOLO와 LLM 학습이 명시돼 있을 뿐, 로봇 조작 IL+RL 완료가 확정돼 있지는 않다([결정사항.md](/home/rokey/ws_cobot2_pjt/cobot2/docs/결정사항.md:63), [LeRobot 공식 릴리스](https://huggingface.co/blog/lerobot-release-v060)). 파일은 변경하지 않았다.