# LeRobot HIL-SERL: M0609·RG2 적용 판단

**판단:** HIL-SERL의 학습 구조는 이번 과제에 참고할 만하지만, 공식 구현을 M0609에 연결해 남은 3~4일 안에 빼빼로 파지까지 실물 강화학습으로 개선한다고 약속하기는 어렵습니다. 우선 **기존 `/pack` 동작에서 빼빼로의 파지 위치·폭·힘 중 한 변수만 보정하는 짧은 과제**로 범위를 줄이는 것이 타당합니다. 팀 기록상 빼빼로는 실물 시험 9회 모두 파지에 실패했고, 폭·힘·높이를 바꿔도 해결되지 않았습니다. [원문확인: 제어 시험 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:27) · [원문확인: LeRobot 과제 권장 길이](https://huggingface.co/docs/lerobot/hilserl)

## 무엇을 학습하는가

[원문확인] 원 논문은 성공·실패 영상으로 **이진 보상 분류기**를 만들고, 사람이 성공시킨 **20~30개 궤적**을 시연 버퍼에 넣은 뒤 온라인 강화학습을 시작합니다. 로봇을 움직이는 *actor*는 관측·동작·보상을 수집하고, *learner*는 시연 버퍼와 온라인 경험 버퍼를 사용해 정책을 갱신합니다. 사람이 개입하면 정책 동작 대신 사람 동작을 실행하며, 그 구간은 시연 버퍼와 강화학습 버퍼 모두에 저장합니다. LeRobot 구현에서는 두 프로세스가 gRPC로 경험과 갱신된 가중치를 주고받습니다. [원문확인: 원 논문 §3.4·§4](https://arxiv.org/html/2410.21845) · [원문확인: LeRobot actor/learner 안내](https://huggingface.co/docs/lerobot/hilserl)

[원문확인] 개입 장치는 게임패드·키보드 또는 리더 암입니다. 게임패드 트리거나 키보드 `space`로 정책을 넘겨받아 짧게 교정하고 다시 돌려줍니다. 논문은 초기에는 자주 개입하되, 성공까지 사람이 오래 조종하는 방식은 가치 추정을 불안정하게 할 수 있다고 설명합니다. **HIL-SERL의 시연 버퍼 사용은 ‘모방학습 정책을 먼저 학습했다’는 뜻이 아닙니다.** 또한 기존 `movel` 명령에 작은 값을 더하는 *residual RL*은 별도 설계입니다. 팀이 구상한 residual 방식과 LeRobot HIL-SERL을 같은 구현으로 발표해서는 안 됩니다. [원문확인: 원 논문 개입 방식·비교 실험](https://arxiv.org/html/2410.21845) · [원문확인: LeRobot 개입 안내](https://huggingface.co/docs/lerobot/hilserl)

## 준비물과 실제 수치

[원문확인] 공식 실물 안내의 준비물은 로봇, 원격 조작용 게임패드·키보드 또는 리더 암, NVIDIA GPU, 기구학용 URDF입니다. 소프트웨어는 LeRobot의 `hilserl` 추가 패키지, 로봇·조작기 설정, 영상과 상태 관측, 리셋 절차가 필요합니다. 안내 예시는 **10Hz, 128×128 영상, 시연 15회, 제어 시간 20초**를 설정하며, 보상 분류기는 선택 사항이라 첫 실험에서는 사람이 성공 여부를 표시할 수 있습니다. 이 숫자들은 설정 *예시*이지 M0609의 검증값이 아닙니다. [원문확인: LeRobot 실물 절차](https://huggingface.co/docs/lerobot/hilserl)

| 구분 | 원문에 보고된 값 | 해석 |
|---|---:|---|
| 초기 시연 | 대개 20~30궤적 | 논문 실험값; 공식 안내 예시의 15회와 구별 |
| 실물 학습 | RAM 삽입 1.5시간·32,000전이, SSD 조립 1시간, USB 파지·삽입 2.5시간 | 장치·과제별 값 |
| 더 긴 사례 | 타이밍 벨트 조립 6시간·108,000전이 | “모두 1~2.5시간”은 부정확 |
| 평가 | 대부분 과제당 100회 | 논문 성공률의 평가 조건 |

[원문확인: 원 논문 결과 표·평가 조건](https://arxiv.org/html/2410.21845) · [원문확인: 원 논문 부록의 전이 수](https://hil-serl.github.io/static/hil-serl-paper.pdf)

[원문확인] 위 학습 시간에는 로봇의 사전 지정 동작·시행·정지·계산이 포함되고, 연구팀은 **RTX 4090 한 장**을 사용했습니다. 논문은 온라인 학습을 에피소드 수 하나로 통일해 보고하지 않고 과제별 시간·전이 수·최대 에피소드 길이를 제시합니다. 따라서 “우리도 몇 회면 끝난다”는 환산은 할 수 없습니다. [원문확인: 원 논문 실험 조건](https://arxiv.org/html/2410.21845) · [원문확인: 원 논문 부록](https://hil-serl.github.io/static/hil-serl-paper.pdf)

## M0609·RG2 연결에서 걸리는 지점

[원문확인] LeRobot의 범용 `Robot` 인터페이스에는 `observation_features`, `action_features`, `connect`, `get_observation`, `send_action`, `disconnect`를 구현할 수 있습니다. 그러나 **현재 HIL-SERL 실물 환경 코드**는 `robot.bus.motors`에서 관절 이름을 얻고, 행동 벡터를 각 모터의 `*.pos` 목표로 보내는 경로를 전제합니다. 따라서 M0609용 `Robot` 클래스 하나만 추가해서는 끝나지 않습니다. DSR 위치 명령과 RG2 Modbus를 받는 환경·행동 변환, 관절 상태 읽기, 리셋 및 취소 처리를 함께 맞춰야 합니다. 공식 시뮬레이션 안내의 준비된 과제도 MuJoCo의 Franka Panda 계열이지 M0609 모델이 아닙니다. [원문확인: LeRobot 새 하드웨어 안내](https://huggingface.co/docs/lerobot/integrate_hardware) · [원문확인: 현재 실물 환경 코드](https://github.com/huggingface/lerobot/blob/main/src/lerobot/rl/gym_manipulator.py) · [원문확인: 시뮬레이션 안내](https://huggingface.co/docs/lerobot/hilserl_sim)

[원문확인·적용 제안] 팀의 팔은 동기식 `movej`·`movel` 위치 명령을 쓰고, RG2는 목표 폭·힘을 Modbus로 보낸 뒤 실제 폭 읽기를 시도하지만 그 값은 아직 확인이 필요합니다. 논문의 접촉 과제는 안전 한계를 둔 임피던스 제어를 사용했으므로 제어 조건도 다릅니다. **먼저** 카메라 좌표에서 파지점까지의 변환, 현재 관절·TCP 상태, RG2 실제 폭, 성공 판정을 확인해야 합니다. 이후 학습 행동을 예컨대 `Δx, Δy, Δz`의 작은 범위로 제한하고, 기존 경로의 작업영역·관절·속도 제한과 정지 기능을 거쳐 DSR 목표로 바꾸는 설계가 필요합니다. 보정 범위는 실측 후 정할 값이며 지금 수치를 정할 근거는 없습니다. [원문확인: 팀 로봇 코드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:11) · [원문확인: RG2 코드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/gripper.py:141) · [원문확인: 원 논문 제어 조건](https://arxiv.org/html/2410.21845) · [원문확인: LeRobot 안전 경계 설정](https://huggingface.co/docs/lerobot/hilserl)

**8GB GPU:** [원문확인] LeRobot 하드웨어 안내는 SAC의 메모리를 **설정 의존적**이라고 적어 HIL-SERL의 8GB 최소 사양이나 이 노트북의 처리량을 보증하지 않습니다. [추론] 영상 해상도·카메라 수·배치를 낮춘 소규모 실험은 시험할 수 있지만, actor·learner·보상 분류기를 함께 띄운 실물 학습의 가능 여부는 실제 VRAM 측정 전까지 **미확인**입니다. 논문의 4090 시간도 4060 Laptop 예상 시간으로 사용할 수 없습니다. [원문확인: LeRobot 하드웨어 안내](https://huggingface.co/docs/lerobot/hardware_guide) · [원문확인: 원 논문 GPU 조건](https://arxiv.org/html/2410.21845)

## 남은 3~4일의 실행 순서

아래 소요일은 논문 수치가 아닌 **팀 일정용 추정**입니다. 각 단계의 통과 여부에 따라 다음 단계로 가는 것이 좋습니다.

1. **반나절~1일:** 기존 빼빼로 파지에서 관측 영상·TCP/관절 상태·명령 폭/힘·성공/실패를 같은 시행 ID로 기록하고, 실제 폭 읽기와 리셋을 확인합니다. 현재 설정의 빼빼로 힘·폭은 임시값입니다. [원문확인: 파지 시험 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:36) · [원문확인: 설정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:225)
2. **반나절~1일:** 사람이 성공시킨 같은 초기 조건의 짧은 파지 궤적을 모으고, 실패 장면도 기록합니다. 성공 판정은 먼저 사람이 확인하고, 영상 분류기는 성공·실패 표본이 충분할 때만 추가합니다. [원문확인: LeRobot 보상 분류기 선택 사항](https://huggingface.co/docs/lerobot/hilserl) · [원문확인: 원 논문 데이터 수집](https://arxiv.org/html/2410.21845)
3. **1~2일, 연결이 되면:** M0609 환경에서 제한된 보정 행동과 사람 개입·정지·리셋을 검증한 뒤 짧은 학습을 시험합니다. **개입 없는 별도 반복 시험**으로 기존 동작과 비교해야 학습 효과를 주장할 수 있습니다. 연결·관측·안전 경계가 이 기간에 검증되지 않으면 실물 HIL-SERL 성과는 미완료로 표시하는 것이 정확합니다. [원문확인: LeRobot actor/learner·개입 절차](https://huggingface.co/docs/lerobot/hilserl) · [원문확인: 원 논문 평가 방식](https://arxiv.org/html/2410.21845)

현재 `/pack` 서버는 기본적으로 `dry_run=true`이며, 저장소의 인터페이스 문서는 계획이 물건 하나씩 `/pack` goal을 보낸다고 명시합니다. 학습 결과를 연결할 위치는 이 **제어 실행 단계**입니다. 이번 조사에서는 파일을 만들거나 고치지 않았고, 제공된 경로에서 `.git`이 없어 `git status`·`git log`로 브랜치와 최신 커밋을 확인하지 못했습니다. [원문확인: 서버 기본값](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_server.py:325) · [원문확인: 파트 인터페이스](/home/rokey/ws_cobot2_pjt/cobot2/docs/인터페이스.md:52)