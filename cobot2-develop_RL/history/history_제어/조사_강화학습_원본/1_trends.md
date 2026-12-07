## 주제 1. 요즘 로봇 조작의 흐름

**범용 로봇 연구에서 가장 눈에 띄는 화두는 VLA이지만, 특정 물건을 안정적으로 집어 상자에 넣는 팀 과제에서는 모방학습과 기존 제어를 함께 쓰는 편이 현실적이다.** OpenVLA는 영상·언어를 받아 동작을 내는 70억 매개변수 모델이며, π₀와 GR00T N1도 범용 동작 모델을 지향한다. 그렇다고 조작 분야 전체의 실용적 주류가 VLA 하나로 정리된 것은 아니다. 과제별 시연으로 동작을 배우는 Diffusion Policy·ACT, 시행 결과로 성능을 높이는 강화학습도 활발하다. 특히 VLA-RL과 ConRFT는 **시연으로 먼저 배운 정책을 강화학습으로 개선**하는 최근 연구다. [원문확인: OpenVLA](https://arxiv.org/abs/2406.09246) · [π₀](https://arxiv.org/abs/2410.24164) · [GR00T N1](https://arxiv.org/abs/2503.14734) · [VLA-RL](https://arxiv.org/abs/2505.18719) · [ConRFT](https://arxiv.org/abs/2502.05450)

| 갈래 | 배우는 것과 이 프로젝트와의 관계 |
|---|---|
| **모방학습** | 시연의 관측→동작 대응을 배운다. Diffusion Policy는 동작 분포를 생성하고, ACT는 짧은 동작 묶음을 예측한다. LeRobot은 ACT 등을 기록·학습하는 도구다. 시연 경로와 로봇 동작 기록이 있어야 팀 동작에 적용할 수 있다. [원문확인: Diffusion Policy](https://arxiv.org/abs/2303.04137) · [ACT](https://arxiv.org/abs/2304.13705) · [LeRobot](https://huggingface.co/docs/lerobot/main/en/cheat-sheet) |
| **강화학습** | 성공·실패 등의 보상으로 시행을 개선한다. 시연 데이터를 함께 쓰는 RLPD는 탐색 부담을 줄이는 방법이고, DAPG는 시연으로 로봇 손 조작의 학습 표본 수를 줄인 선례다. 논문 성과가 곧 팀 로봇의 성공률을 뜻하지는 않는다. [원문확인: RLPD](https://arxiv.org/abs/2302.02948) · [DAPG](https://arxiv.org/abs/1709.10087) |
| **VLA** | 영상·언어 지시·동작을 한 모델에서 연결해 여러 과제를 다루려 한다. 팀의 **STT→LLM→계획→두산 API** 구조는 LLM이 동작을 직접 출력하는 VLA가 아니다. [원문확인: OpenVLA](https://arxiv.org/abs/2406.09246) · [팀 제어 코드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:201) |

### “모방으로 시작해 강화로 다듬기”는 무엇을 뜻하나

방법은 하나가 아니다. **Residual RL**은 기존 제어 명령에 학습한 작은 보정 명령을 더한다. **RLPD**는 과거 시연·시행 데이터를 새 온라인 시행과 함께 학습한다. **DAPG**는 강화학습에 시연의 영향을 준다. 최근 **VLA-RL·ConRFT**는 사전 학습한 VLA 자체를 강화학습으로 개선한다. 모두 출발점은 다르므로, 시연 데이터를 저장하거나 보정값을 손으로 조정한 것만으로 “모방학습+강화학습 적용”이라고 부를 수는 없다. [원문확인: Residual RL](https://arxiv.org/abs/1812.03201) · [RLPD](https://arxiv.org/abs/2302.02948) · [DAPG](https://arxiv.org/abs/1709.10087) · [VLA-RL](https://arxiv.org/abs/2505.18719)

팀에는 **한 물건의 한 동작만 고르는 실험**이 맞다. 예를 들어 빼빼로의 파지 위치 오차 또는 RG2 닫힘 폭을 대상으로, 기존 성공 동작 기록에서 작은 보정량을 모방학습하고, 동일한 보정 변수의 성공·실패 보상으로 시뮬레이션에서 추가 학습한다. 기준 동작과 학습 후 동작을 같은 초기 위치에서 반복 비교해야 목표 문장의 “움직임을 조정한다”를 결과로 뒷받침할 수 있다. 이는 연구 결과의 직접 재현이라는 주장이 아니라, 팀 제어 구조에 맞춘 **제안**이다. 현재 코드는 `movej`·`movel` 위치 제어를 사용하고 `/pack`은 기본 `dry_run`이며, 이전 제어 기록도 전체 잡기 대신 작은 변수 하나를 시험하자고 제안했다. [원문확인: Residual RL](https://arxiv.org/abs/1812.03201) · [제어 코드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:201) · [dry_run 설정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_server.py:325) · [제어 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-30_1010_적재조사-빈틈활용-꽉채우기.md:47)

| 남은 3~4일·8GB GPU에서 | 판단 |
|---|---|
| **가능한 목표** | 기존 위치 제어를 기준으로 시연 기록을 모아 **작은 보정 정책의 모방학습 → 같은 변수의 제한된 시뮬레이션 강화학습 → 기준 대비 평가**를 시도. 실제 로봇 적용 여부는 별도로 검증해야 한다. [원문확인: Residual RL](https://arxiv.org/abs/1812.03201) · [팀 동작 단계](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/robot_control_코드구조_읽기안내.md:141) |
| **조건부 가능** | ACT 소규모 실험은 공식 LeRobot 안내의 대략적 학습 메모리 2~6GB 범위에 든다. 다만 **M0609·RG2의 동작 기록 수집과 연결은 별도 작업**이며, GPU 메모리가 맞는다는 사실만으로 3~4일 내 실물 시연이 보장되지는 않는다. [원문확인: LeRobot 하드웨어 안내](https://huggingface.co/docs/lerobot/main/en/hardware_guide) · [팀 인터페이스](/home/rokey/ws_cobot2_pjt/cobot2/docs/인터페이스.md:52) |
| **이번 일정의 목표로 삼기 어려움** | 공식 안내의 기본 설정 기준 Diffusion Policy는 약 8~14GB, SmolVLA는 약 10~16GB, 대형 VLA는 약 24~40GB 학습 메모리를 제시한다. 배치 축소 등의 여지는 있지만, 8GB 한 대로 범용 VLA 학습·강화학습까지 완성한다는 계획은 근거가 약하다. [원문확인: LeRobot 하드웨어 안내](https://huggingface.co/docs/lerobot/main/en/hardware_guide) |

따라서 발표 문구는 **두 학습을 실제로 실행하고 비교 결과를 얻은 범위에 맞춰** 쓰는 것이 정확하다. 현재 확인한 저장소 기록만으로는 모방학습·강화학습이 로봇 동작에 이미 적용됐다고 확인할 수 없다. 또한 이 경로에서는 `.git`이 확인되지 않아 브랜치와 최신 커밋은 확인하지 못했다. [제어 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-30_1010_적재조사-빈틈활용-꽉채우기.md:48)