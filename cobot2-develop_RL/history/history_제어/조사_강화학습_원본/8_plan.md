# M0609 잡기 동작의 모방학습·강화학습 실행 계획

**이번 3~4일의 대상은 빼빼로 한 종류, 첫 잡기의 위치 보정입니다.** 현재 동작은 `pre_grasp → grasp → lift`를 거쳐 동기 `movel`로 내려가며, 빼빼로 실물 시험에서는 첫 잡기 9회가 모두 실패했습니다. 폭 읽기 0.0 문제도 남아 있어 현재 `/pack` 성공 로그를 학습 정답이나 보상으로 쓰면 안 됩니다. [motion_steps.py:11](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:11), [실물 시험 기록:27](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:27), [executor.py:50](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:50)

팀원 제안인 *residual RL → PPO 교사 → DAgger 이미지 학생*은 장기 설계로 둡니다. 그 안에는 이미지 두 시점, 참 상태를 보는 가상 교사, 학생 학습, 실시간 TCP 속도 명령이 들어갑니다. 이번 계획은 기존 위치제어 경유점을 유지한 채 작은 보정값을 학습하는 범위입니다. 두산 래퍼의 이동은 명령 완료를 기다리는 동기 방식입니다. [Phase2_수학계획.html:750](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:750), [Phase2_수학계획.html:762](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:762), [Phase2_수학계획.html:911](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:911), [robot.py:22](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/robot.py:22)

```mermaid
flowchart LR
    A["0. 폭 읽기·독립 성공 판정"] --> B["1. 규칙 동작과 사람 보정 시연 기록"]
    B --> C["2. 시연 보정값 모방학습"]
    C --> D["3. MuJoCo에서 제한된 보정 학습"]
    C --> E["4. 실물 소수 시행: 안전 범위 내 보정"]
    D --> E
    E --> F["5. 같은 배치에서 규칙 / IL / IL+RL 평가"]
    A -->|판정 불가| G["영상·사람 판정으로 기록하고 실물 RL 보류"]
```

## 0단계 — 학습 전에 통과할 조건

1. **RG2 폭 읽기 확인.** `gripper.py`는 Modbus 신호를 등록하고 레지스터 267을 읽어 0.1 mm 단위로 바꿉니다. 설정에는 레지스터 종류 `2`가 적혀 있지만, 팀의 `pymodbus` 사례는 FC3 읽기였다고 주석에 남아 있습니다. 담당자가 TP에서 그리퍼를 빈손으로 여러 폭에 열고 닫아 **TP 표시 폭·직접 잰 폭·원시 레지스터값·코드 반환값**을 같은 시각에 대조하십시오. 267의 주소 기준과 FC3/FC4를 각각 확인하고, 물건을 끼운 경우에도 값이 달라지는지 확인합니다. `0.0`이 반복되면 센서값으로 채택하지 않습니다. 설정 힘은 측정된 파지력이 아닙니다. [gripper.py:131](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/gripper.py:131), [gripper.py:149](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/gripper.py:149), [robot.yaml:121](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:121)

2. **성공 판정 고정.** 시험 단위는 물건 하나의 **첫 잡기 시도**로 합니다. [제안] 지정 높이까지 든 뒤 2초 유지하고 물건이 그리퍼에 남아 있으면 `grasp_success=true`; 놓쳤거나 재시도했으면 첫 시도는 실패입니다. 적재 성공은 별도로 상자 안 목표 영역, 이웃 물건 상태, 손상 여부를 영상과 사람 판정으로 기록합니다. 지금 `grip_check_mode: warn`은 폭이 틀려도 진행하고, 폭을 읽지 못하면 확인 자체를 건너뜁니다. 따라서 이 모드를 둔 시험의 `/pack` 결과는 독립 성공 판정이 아닙니다. [조사 기록:52](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:52), [robot.yaml:111](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:111), [executor.py:53](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:53)

3. **실물 진입 조건.** 빈손 `dry_run`에서 보정 전후 목표, 좌표 단위, 이동 순서와 안전 검사 통과를 확인하고, TP 조작자 한 명이 비상정지를 맡습니다. 보정 상한은 임의의 숫자로 확정하지 말고, 사람이 TP로 안전하게 확인한 구간 안에서 정하십시오. 기존 코드는 계획에서 `check_task`를 호출하고 저속 설정을 사용합니다. 보정 적용 뒤에도 같은 검사를 다시 거쳐야 합니다. [pack_plan.py:390](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:390), [robot.yaml:38](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:38), [robot.yaml:47](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:47)

## 1단계 — 시행을 데이터로 만들기

**시연자는 로봇이 아니라 사람입니다.** 제어 담당이 카메라 인식값과 기본 잡기 목표를 보고, TP 조그 또는 수동 입력으로 안전한 `x, y` 보정값을 정합니다. 사람이 승인한 목표로 기존 집기 순서를 실행하고, 실패도 버리지 않고 남깁니다. 빼빼로 9회 실패의 높이·폭·힘 변경 기록은 원인 분석 자료이지만, 같은 관측에 대해 사람이 승인한 위치 보정 정답이 없으므로 그대로 BC 학습 표본으로 세지 않습니다. [실물 시험 기록:36](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:36)

**[추정] 목표 수량:** 안전하게 승인된 시연 20~30회, 그중 성공·실패를 모두 기록합니다. 시작 위치와 물건 각도를 3~5개 배치로 나누고, 평가용 배치 하나는 학습에서 빼 둡니다. 시간이 모자라 10회 미만이면 모델의 일반화 주장 없이 수집·재생 검증까지만 발표합니다.

시행 하나는 JSONL 한 줄로 저장하는 형식을 제안합니다. 다음 값은 **형식 예시이며 관측 결과가 아닙니다.**

```json
{"trial_id":"20261130-001","order_id":"example","instance_id":"P001-1","policy":"human","policy_version":"demo-v1","phase":"grasp","stamp":"2026-11-30T15:00:00+09:00","frame":"BASE","unit":"mm","product_id":"P001","camera_pick_xy_mm":[600.0,-180.0],"camera_yaw_deg":0.0,"tcp_posx_mm_deg":[580.0,-160.0,90.0,180.0,180.0,0.0],"base_grasp_xy_mm":[600.0,-180.0],"human_delta_xy_mm":[2.0,-1.0],"applied_delta_xy_mm":[2.0,-1.0],"open_width_cmd_mm":110.0,"grip_width_cmd_mm":79.0,"grip_force_cmd_n":8.0,"rg2_width_raw":null,"rg2_width_mm":null,"width_valid":false,"first_grasp_success":false,"lift_hold_s":0.0,"placement_success":null,"damage":false,"terminal_reason":"slip","judge":"human_video","video_ref":"trial-001.mp4"}
```

기록 위치는 다음처럼 나누면 원인 추적이 됩니다.

- `pack_plan.plan_goal`이 `PickPlaceTask`와 단계 목록을 만든 **직후** 기본 목표와 적용 보정값을 기록합니다. 보정된 `grasp`뿐 아니라 그 위 접근점·들기 목표까지 일관되게 옮긴 뒤 `check_task`를 다시 호출해야 합니다. 새 기능 코드는 규칙대로 `ws/src/<새패키지>/`에 두고, 기존 제어 패키지에 필요한 연결은 별도 제안으로 남깁니다. [pack_plan.py:390](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_plan.py:390), [motion_steps.py:136](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/motion_steps.py:136), [프롬프트.md:72](/home/rokey/ws_cobot2_pjt/cobot2/프롬프트.md:72)
- `execute_steps`의 `on_step`은 **실행 직전**에만 호출됩니다. 이곳에서 명령·시각을 찍고, `run_step` 반환 뒤 완료 시각·예외를 찍도록 설계합니다. 그리퍼의 원시 폭과 환산 폭은 `read_width_mm` 경계에서 함께 남겨야 `0.0`의 출처를 찾을 수 있습니다. [executor.py:16](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/executor.py:16), [gripper.py:149](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/gripper.py:149)
- `GoalRunner.run`의 물건별 성공·예외 지점에 영상 판정과 `terminal_reason`을 결합합니다. 현재 `StepWatcher.holding`은 앞선 닫기 명령이 완료되면 참이 되는 **명령 상태**여서 실제 물건 보유의 정답으로 쓰면 안 됩니다. 기존 `run_log`는 목표별 한 줄 로그이므로 학습 표본의 관측·행동·판정은 별도 JSONL로 남깁니다. [pack_server.py:76](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_server.py:76), [pack_server.py:126](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/robot_control/pack_server.py:126), [robot.yaml:330](/home/rokey/ws_cobot2_pjt/cobot2/ws/src/robot_control/config/robot.yaml:330)

## 2단계 — 모방학습(IL)

입력은 **실행 직전에 실제로 얻을 수 있는 값만** 씁니다: 카메라 추정 물건 중심과 각도, 기본 목표와의 차이, TCP 위치, 물건 크기·ID, 카메라 신뢰도. 각 연속값의 평균·표준편차는 훈련 자료에서만 계산하고 평가에도 그대로 사용합니다. 출력은 사람이 승인한 `Δx, Δy`(mm) 두 값입니다. 처음에는 폭·힘·높이를 동시에 학습하지 않습니다. 폭과 힘을 바꿔도 실패한 9회 기록만으로 위치 오차와 손끝 접촉 원인을 분리할 수 없기 때문입니다. [조사 기록:57](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:57), [실물 시험 기록:76](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:76)

모델은 **작은 MLP(예: 32·32 은닉층)**로 시작합니다. 손실은 사람이 승인한 보정과 예측 보정의 Huber 손실에 작은 `‖Δ‖²` 벌점을 더합니다. 표본이 적으면 0 보정·훈련 자료 중앙값 보정도 함께 평가해야 합니다. 가우시안 과정 회귀는 표본이 수십 개인 동안 예측 불확실도를 얻기 좋지만, 물건 종류를 늘릴 때 입력 설계와 커널 선택이 부담입니다. 이번에는 MLP와 중앙값 기준선을 먼저 비교하고, MLP가 불안정하면 GP를 후보로 둡니다. **시연으로 실제 가중치를 학습시킨 결과에만 IL이라는 이름을 붙입니다.** [조사 기록:35](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:35)

아래는 학습 부분의 **골격**입니다. `train.jsonl`은 성공 판정과 사람이 승인한 보정이 있는 시연만 담는다고 가정합니다.

```python
import json
import numpy as np
import torch
from torch import nn

rows = [json.loads(s) for s in open("train.jsonl", encoding="utf-8")]
X = np.array([r["features"] for r in rows], dtype=np.float32)
Y = np.array([r["human_delta_xy_mm"] for r in rows], dtype=np.float32)
mu, sd = X.mean(0), X.std(0).clip(min=1e-6)
x = torch.tensor((X - mu) / sd)
y = torch.tensor(Y)
net = nn.Sequential(nn.Linear(x.shape[1], 32), nn.Tanh(),
                    nn.Linear(32, 32), nn.Tanh(), nn.Linear(32, 2))
opt = torch.optim.Adam(net.parameters(), lr=1e-3)
for _ in range(300):
    pred = net(x)
    loss = nn.functional.huber_loss(pred, y) + 1e-4 * pred.square().mean()
    opt.zero_grad()
    loss.backward()
    opt.step()
torch.save({"model": net.state_dict(), "mean": mu, "std": sd},
           "bc_delta.pt")
```

`features` 생성, 시행별 훈련·평가 분리, 안전 상한 적용은 별도 코드가 필요합니다. 특히 같은 물건 배치의 연속 프레임을 훈련과 평가에 나누면 성능이 부풀려집니다.

## 3단계 — 강화학습(RL) 두 경로

| 경로 | 관측·행동 | 보상·종료 | 이번 일정의 판단 |
|---|---|---|---|
| **실물 제한 시행** | 시작 관측과 재촬영 관측에서 카메라 추정 중심·TCP·직전 결과를 사용합니다. 각 동기 명령이 끝난 **경유점 사이**에 BC 출력 위 `Δx, Δy`를 더합니다. | [제안] 독립 확인한 첫 잡기 성공 `+1`, 실패 `0`, 안전 중단 `-1`, 보정 크기 작은 벌점. 성공·실패·관측 상실·안전 중단·시간 초과를 구분해 종료하고 매회 물건을 같은 시작 배치로 되돌립니다. | **[추정] 10~20회**의 추가 실물 시행으로 SAC를 신뢰성 있게 학습시키기는 어렵습니다. 같은 상황에서 보정 후보 몇 개를 고르는 **맥락 밴딧**이 표본 사용에는 맞지만, 단발 후보 선택만 했다면 발표에서 다단계 RL이라 부르지 않습니다. SAC를 시험하려면 재관측 후 두 번째 행동이 있는 환경과 재생 버퍼가 필요합니다. |
| **MuJoCo 가상** | 실물에서 쓸 관측에 잡음을 더합니다. 행동은 경유점별 연속 `Δx, Δy`로 제한합니다. | [제안] 물체를 들어 유지하면 `+1`, 상자 목표에 놓으면 추가 `+1`, 충돌·낙하 `-1`, 시간·큰 보정 작은 벌점. 성공·실패·안전 한계·스텝 상한에서 종료합니다. | 규칙 경로와 동일한 동기 단계 추상화로 먼저 구현하고 SAC를 시험합니다. 실물 보상과 가상 보상은 따로 보고합니다. |

SAC와 PPO 모두 널리 쓰이는 구현이 있지만, **SB3 SAC의 행동 공간은 연속 `Box`**입니다. 팀원 문서의 `팔 연속 + 그리퍼 이산` 동시 출력은 SB3 기본 정책에 바로 넣을 수 없으므로 이번에는 그리퍼 열기·닫기를 기존 단계가 맡게 합니다. [SB3 2.9.2 알고리즘 표](https://stable-baselines3.readthedocs.io/en/v2.9.2/guide/algos.html), [Phase2_수학계획.html:872](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:872)

**2026-11-30 웹 확인 버전:** `stable-baselines3 2.9.2`, `gymnasium 1.4.0`, `mujoco 4.0.1`이 공개되어 있습니다. 재현용 환경은 설치 전에 버전을 고정하고, MuJoCo 4 계열의 예제·API는 설치 버전 문서로 다시 확인하십시오. [SB3 PyPI](https://pypi.org/project/stable-baselines3/), [Gymnasium PyPI](https://pypi.org/project/gymnasium/), [MuJoCo PyPI](https://pypi.org/project/mujoco/)

가상 장면의 최소 구성은 **작업대, 빼빼로 충돌 상자 하나, 로봇 팔, 그리퍼 접촉 형상, 목표 표시**입니다. 상자 안 적재까지 시험할 때 바닥과 벽 네 장을 추가합니다. 외부 협동1 xacro는 `tool0`에 RG2를 붙이는 참고 자료이고, RG2 매크로에는 서로의 관절을 따라가는 `mimic` 손가락 관절이 있습니다. URDF를 MuJoCo로 읽은 뒤 손가락이 실제로 대칭으로 닫히는지, 접촉할 때 물체가 미끄러지거나 관통하지 않는지 별도로 확인해야 합니다. 처음에는 복잡한 메쉬 대신 단순 충돌 형상을 쓰고, `.dae` 메쉬 변환과 경로 정리는 그다음입니다. 외부 코드를 쓸 때는 저장소의 `ws/src/<새패키지>/`로 가져와 작업합니다. [외부 xacro:7](/home/rokey/ws_cobot_pjt/ws_dsr/src/rg2/m0609_rg2_bringup/xacro/my_m0609_rg2.urdf.xacro:7), [RG2 매크로:118](/home/rokey/ws_cobot_pjt/ws_dsr/src/rg2/m0609_rg2_bringup/urdf/onrobot_rg2_model_macro.xacro:118), [MuJoCo 모델 문서](https://mujoco.readthedocs.io/en/stable/modeling.html)

**CPU 시간은 측정 전 추정만 가능합니다.** [추정] 이미지 렌더링 없는 단순 장면에서 전체 환경·학습 처리량을 100~500 스텝/초로 *가정*하면 10만 스텝은 약 3~17분, 100만 스텝은 약 0.6~2.8시간입니다. 이는 물리 스텝이 아닌 **Gymnasium의 `env.step` 처리량**을 가정한 계산입니다. 이 PC의 8코어·RAM 7GB에서는 먼저 1만 스텝의 벽시계 시간을 재고 `목표 스텝 ÷ 실측 스텝/초`로 일정을 다시 잡으십시오. 접촉 계산·리셋·렌더링이 늘면 더 오래 걸립니다. 팀원 RTX 4060 8GB 노트북도 장면 구축과 접촉 검증 시간을 줄여 주지는 않습니다. 문서의 16코어·31GB 환경 가정은 이번 PC 조건에 적용하지 않습니다. [Phase2_수학계획.html:797](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:797), [Phase2_수학계획.html:849](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:849)

## 4단계 — 비교 실험

물건 종류·상자·카메라·조명·시작 좌표와 판정자를 고정합니다. 평가 배치 3~5개를 미리 표시하고, 방법 순서는 번갈아 배치합니다. **규칙 / IL / IL+RL** 각각 [추정] 최소 10회, 가능하면 30회 첫 잡기를 목표로 합니다. 10회는 시연용 경향만 보여 주며, 30회도 우월성의 확증은 아닙니다. 훈련에 쓰지 않은 시작 위치를 포함하고, 재시도 성공은 별도 열로 셉니다. `성공/시행`, 낙하·손상, 평균·중앙 사이클 시간, 위치 오차, 사람 개입 횟수, 실패 이유를 모두 제시하십시오. 시뮬레이션 결과는 실물 표와 분리합니다. [조사 기록:122](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:122), [조사 기록:133](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:133)

## Day 1~4 일정

| 날 | 산출물 | 통과 기준 | 안 되면 |
|---|---|---|---|
| **Day 1** | RG2 원시값 대조표, 영상 판정 규칙, JSONL 형식, 안전한 시험 배치 | 빈손·물건 끼움에서 폭 변화 확인 **또는** 폭값 무효로 표시하고 사람 판정 절차 확정 | 폭 센서 진단을 이어가되 실물 RL은 보류 |
| **Day 2** | 사람 승인 시연 20~30회 목표, 독립 평가 배치, BC 모델 | 학습 표본에 관측·정답·판정·영상 연결이 있고, 보류 배치에서 0 보정 기준선과 비교 가능 | 표본이 적으면 GP/중앙값 보정과 수동 보정 재현까지만 |
| **Day 3** | 단순 MuJoCo 장면, 규칙 경로 재현, 1만 스텝 속도 측정, SAC 시험 기록 | 리셋·단위·손가락 접촉·안전 한계 확인 후 학습 곡선 확보 | RG2 변환이 막히면 팔 끝·평행 그리퍼 근사 장면으로 범위를 명시 |
| **Day 4** | 같은 배치의 세 방법 결과표, 실패 영상, 발표용 주장 목록 | 독립 판정과 시행 수를 붙여 실물 결과 보고 | RL 실물 검증이 없으면 **IL 실물 결과와 RL 가상 결과를 분리**해 발표 |

## 주요 위험과 발표 표현

가장 큰 위험은 **잘못된 성공 신호**, **손끝 접촉 원인을 위치 오차로 오인하는 것**, **시뮬레이션 접촉을 실물로 과신하는 것**입니다. 폭 0.0은 무효 처리하고 영상 판정으로 교차 확인합니다. 빼빼로의 9회 실패에는 손끝이 옆면을 스치고 위쪽 힘이 생긴 관찰이 있어, 위치 보정 전 손끝 높이와 파지 접촉을 TP에서 확인해야 합니다. MuJoCo에서는 마찰·질량·관측 오차를 바꿔 시험하되, 그 결과를 실물 개선의 증거로 삼지 않습니다. 보정 적용은 기존 안전 검사, 저속 이동, 사람의 정지 권한 안에서만 합니다. [실물 시험 기록:31](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:31), [실물 시험 기록:76](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/2026-11-29_0910_상자넣기-밀기동작-쥐기힘확인.md:76), [조사 기록:73](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:73)

- **결과가 확인되면 말할 문장:** “사람이 승인한 잡기 위치 보정 시연 ○회로 모방학습 모델을 학습했고, 별도 배치에서 규칙 제어 ○/○회와 비교해 ○/○회를 기록했습니다.” “MuJoCo의 단순화한 장면에서 SAC 보정 정책을 학습하고 ○/○회 평가했습니다.” 실물 IL+RL 평가까지 끝났다면 그 **실제 시행 수와 판정 기준**을 붙여 말합니다.
- **현재 근거로 말하면 안 되는 문장:** “빼빼로 잡기를 해결했다”, “폭 센서가 성공을 검증했다”, “MuJoCo에서 학습했으므로 실물에서도 개선된다”, “PPO 교사와 DAgger 이미지 학생을 구현했다”, “사람이 손으로 조정한 보정값이 강화학습 결과다.” 제안 문서 자체도 코드·학습·실물 시험을 하지 않았다고 밝힙니다. [Phase2_수학계획.html:1231](/home/rokey/ws_cobot2_pjt/cobot2/Phase2_수학계획.html:1231), [조사 기록:83](/home/rokey/ws_cobot2_pjt/cobot2/history/history_제어/조사_강화학습_모방학습.md:83)

이번 답변에서는 파일 수정·빌드·로봇 실행을 하지 않았습니다. `git status`와 `git log`는 현재 폴더에서 저장소를 찾지 못해 기준 커밋을 확인하지 못했습니다.