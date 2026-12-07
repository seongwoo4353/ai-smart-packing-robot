# 주제 2. 강화학습은 크기보다 과제 설계

**권고:** 남은 3~4일에는 팔 전체의 궤적을 이미지에서 학습시키기보다, 기존 잡기·놓기 동작을 유지하면서 **물건별 파지 파라미터를 조정하는 작은 과제**가 적합하다. 현재 제어 코드는 접근 → 수직 하강 → RG2 닫기 → 들어 올리기를 이미 수행하며, 파지 폭·힘·높이를 설정값으로 받는다. 빼빼로는 폭·힘·높이를 바꾼 9회 시험에서 잡기에 실패했다. [제어 코드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:121), [실물 시험 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:27)

```mermaid
flowchart LR
  A["STT → LLM"] --> B["적재 계획"]
  B --> C["기존 잡기·놓기 동작"]
  D["시연에서 배운 기본값"] --> C
  E["성공 결과로 조정한 작은 보정값"] --> C
  C --> F["두산 위치 제어·RG2"]
```

**무엇을 학습할지 먼저 고정해야 한다.** 첫 과제의 관측은 `상품 ID·DB 폭·카메라 물체 중심/자세·명령한 폭/힘·직전 결과`처럼 실물에서도 얻는 **상태값**으로 충분하다. 이미 손목 카메라 보정 경로가 있으나 기본값은 꺼져 있다. 시뮬레이터의 정확한 물체 위치를 관측에 넣고 실물에서는 그 값을 얻지 못하면 평가가 성립하지 않는다. 이미지 입력은 별도 인지 학습과 렌더링까지 필요하므로 이번 일정의 첫 실험에서는 뒤로 미루는 판단이다. [설정](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:272), [ManiSkill 관측 설명·원문확인](https://maniskill.readthedocs.io/en/latest/tasks/index.html)

행동도 단계적으로 좁힌다. **1안**은 한 번 잡기 전에 `닫는 목표 폭 보정·힘·파지 높이 보정` 세 값만 고른다. **2안**은 잡기 직전 촬영 결과에 따라 말단 위치를 작은 범위에서 보정한다. 관절별 명령을 직접 학습시키는 방식은 현재의 `movej/movel` 위치 제어와 안전 검사 경계를 크게 바꾸므로 이번 과제에는 부담이 크다. 두산 명령은 기존 동작 생성기가 실행하고, 학습 결과는 허용 범위로 제한한 *목표값 보정*으로 넣는 것이 구체적인 접점이다. [제어 코드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:237), [잔차 정책 연구·원문확인](https://arxiv.org/abs/2509.19301)

**보상과 리셋이 모델보다 급하다.** 한 에피소드는 ‘물건을 같은 시작 위치에 놓음 → 집음 → 일정 높이로 듦 → 지정 위치에 놓음 → 결과 확인’으로 정의한다. 성공은 *들 때 유지*, *놓은 뒤 목표 영역 안*, *상자 찌그러짐·파손 없음*을 따로 기록한다. 최종 성공/실패는 희소 보상으로 두고, 시뮬레이션 학습에서만 거리·높이·충돌 같은 밀집 보상을 보조로 쓸 수 있다. 실패 뒤에는 물건 위치와 자세, 그리퍼 열림, 로봇 시작 자세를 재설정해야 비교가 가능하다. 현재 RG2 폭 읽기가 0으로 남고 `warn` 설정이면 잡지 못해도 계속 진행하므로, **실물 성공 판정 방법을 확인하기 전에는 학습 점수를 신뢰할 수 없다.** [제어 코드](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:50), [기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:76), [DemoStart의 희소 보상·시연 설계·원문확인](https://arxiv.org/abs/2409.06613)

| 시뮬레이터 | 이 장비·일정에서의 판단 |
|---|---|
| **MuJoCo** | URDF를 읽지만 표현 범위가 제한돼 접촉·구동부를 확인해야 한다. 상태 기반의 작은 과제를 먼저 만들 후보. [공식 문서·원문확인](https://mujoco.readthedocs.io/en/latest/modeling.html) |
| **ManiSkill** | URDF/MJCF 로봇을 가져올 수 있고 CPU·GPU 실행을 지원한다. 다만 RG2 제어기·손목 센서·마찰은 직접 정의하고 검증해야 한다. 8GB에서 *우리 장면*이 학습 가능한지는 확인하지 못했다. [공식 문서·원문확인](https://maniskill.readthedocs.io/en/latest/user_guide/tutorials/custom_robots.html) |
| **PyBullet** | `loadURDF`와 GUI 없는 실행 경로가 있어 간단한 비교 실험 후보. 파지 접촉 결과가 실물과 맞는지는 별도 검증이 필요하다. [공식 가이드·원문확인](https://github.com/bulletphysics/bullet3/blob/master/docs/pybullet_quickstart_guide/PyBulletQuickstartGuide.md.html) |
| **Isaac Lab** | URDF 변환 경로는 있다. 다만 현재 공식 문서의 **Isaac Sim 포함 구성** 권장치는 VRAM 16GB이므로 8GB 노트북에서 이를 주 경로로 정하기 어렵다. Isaac Lab의 Newton 전용 구성은 요구량이 과제별로 달라 **8GB 가능 여부 미확인**이다. [공식 설치 문서·원문확인](https://docs.nvidia.com/isaaclab/isaac-lab/installation) |

기록에는 M0609+RG2 **xacro가 저장소 밖에 있다**고 적혀 있다. 이 대화에서는 해당 원본을 열어 보거나 변환·시뮬레이터 적재를 시험하지 않았다. 따라서 어느 엔진에서도 즉시 동작한다고 단정할 수 없다. [조사 기록](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-30_1010_적재조사-빈틈활용-꽉채우기.md:46)

**방법 선택:** 폭·힘·높이를 *한 번* 고르고 결과만 받으면 문맥적 밴딧 또는 베이지안 최적화가 작은 실물 시험에 맞는다. 특히 베이지안 최적화는 파지 시험 횟수가 비쌀 때 후보를 고르는 연구가 있다. 다만 이것만으로는 “동작 중 강화학습으로 움직임을 조정했다”는 발표 문장을 충분히 보여주기 어렵다. 그 문장을 실험으로 뒷받침하려면 ‘촬영 → 소폭 위치 보정 → 닫기 → 들어 올린 뒤 유지·재시도 판단’처럼 **관측과 행동이 두 단계 이상 이어지는 과제**를 만들고, 시연 동작을 기본 정책으로 삼아 RL이 제한된 보정값을 학습하게 한다. [문맥적 밴딧 정의·원문확인](https://ora.ox.ac.uk/objects/uuid%3Aff65d9b0-624c-42da-9055-ccb85d515341/files/sv118rf95v), [파지 최적화·원문확인](https://arxiv.org/abs/2402.07024), [시연+RL 연구·원문확인](https://arxiv.org/abs/2302.02948)

시연은 기존 성공 동작의 `관측·명령·결과`를 같은 형식으로 저장해 기본값 학습에 쓰고, RL을 진행한다면 시연과 새 경험을 함께 학습 자료로 사용한다. 시뮬레이션에서는 물체 위치 오차, 마찰, 질량, 카메라 오차와 RG2 접촉 조건을 바꿔 시험하되, **무작위화만으로 실물 전이를 보장하지는 않는다**. 발표에는 고정 설정 대비 동일 물건·동일 시작 조건의 잡기 성공률, 파손 수, 놓기 오차를 제시하고, 개선이 확인된 범위만 주장하는 것이 정확하다. [RLPD·원문확인](https://arxiv.org/abs/2302.02948), [DemoStart·원문확인](https://arxiv.org/abs/2409.06613)

현재 폴더에는 `.git`이 없어 `git status`·`git log` 기준 커밋은 확인하지 못했다. 파일 수정과 빌드는 하지 않았다.