# 두산 M0609 연결 시험 (계획 → /pack → 로봇 동작)

> 2026-11-28 · 계획 파트(4kdia). 가상 로봇(두산 에뮬레이터)으로 4종 1개씩 "전부 적재"까지 확인함.
> 실제 로봇은 아래 순서대로, **처음엔 물건 없이 느리게** 시험한다.

## 무엇이 움직이나

```
send_order ─/order─▶ planner(계획) ─/pack─▶ pack_sim_server ─movel─▶ 두산 M0609
                       ▲                         └─ RG2 (gripper:=onrobot 일 때)
        fake_perception(작업대 위 4종 자리, 가정값)
```

| 노드 | 하는 일 |
|---|---|
| `dsr_bringup2` | 두산 로봇 연결 (가상: 에뮬레이터 도커 / 실제: 컨트롤러 IP) + RViz |
| `planner` | 주문 → 가장 작은 상자 · 배치 · 순서 · 쥐는 방향 → `/pack` goal |
| `pack_sim_server` | `/pack` → TCP 경유점 → 두산 `movel` 실행, 그리퍼 열기 · 닫기 |
| `fake_perception` | `perception:=fake`(기본): 실제 인지 노드가 없어 작업대 위 물건 자리를 정해진 값으로 줌 |
| (MongoDB 인식 결과) | `perception:=mongo`: 인지 시험 스크립트 `observe_pick.py --observe` 가 MongoDB 에 저장한 최근 인식 결과(로봇 베이스 좌표 · length 방향 yaw · 윗면 높이)를 계획이 직접 읽음 |

## 시연 흐름 (2026-11-28)
```
① 물건을 작업대 Y− 쪽(홈 위)에 겹치지 않게 놓기 (상자 놓는 빨간 테이프 자리 밖)
② launch → 주문(send_order 또는 음성)
③ 계획: 인식 → 가장 작은 상자 · 적재 자리 · 순서 → /alert "N호 상자를 빨간 테이프 자리에 놓아 주세요"
④ RViz(상자 · 놓을 자리 · 물건 3D) + 확인 팝업: 위에서 본 배치 · 물건 표 → "작업을 수행하시겠습니까?" 네 / 아니오
⑤ 사람이 N호 상자를 테이프 자리에 놓고 "네"
⑥ 물건을 하나씩: 그리퍼 닫힌 채 시작 → 집는 자리 위에서 'DB 쥐는 폭 + 20' 으로 열기 → 내려가 쥐기(닫기, 잡힘 확인)
   → 상자 자리로 옮겨 열고 내려놓기 → 다시 닫기 → /pack 결과를 받고 다음 물건 (실패하면 남은 물건 재계획)
⑦ 상자에 다 안 들어간 물건이 있으면 "채운 상자를 치워 주세요" → 다음 상자 계획 → ④ 부터 반복 (물건이 남지 않을 때까지)
```
팝업 없이(화면 없음) 확인: `popup:=false` 로 띄우고
`ros2 service call /plan/confirm packing_interfaces/srv/PlanConfirm "{order_id: '<주문 ID>', confirm: true}"`

## 0. 준비

| 항목 | 값 |
|---|---|
| 로봇 컨트롤러 IP | `192.168.1.100` (실제 로봇) |
| RG2 컴퓨트 박스 | `192.168.1.1:502` (Modbus TCP) |
| PC | 같은 대역(192.168.1.x)에 유선 연결 |
| 워크스페이스 | `~/cobot2` (이 저장소) + `~/cobot2_ws` (doosan-robot2, m0609_rg2_bringup) |
| 파이썬 | `pip install pymodbus` (그리퍼 실제 동작 시) |

모든 터미널에서 같은 도메인을 쓴다.
```bash
export ROS_DOMAIN_ID=47
source /opt/ros/jazzy/setup.bash
source ~/cobot2_ws/install/setup.bash
source ~/cobot2/ws/install/setup.bash
```

## 1. 코드 받기 · 빌드
```bash
cd ~/cobot2 && git pull
cd ~/cobot2/ws && colcon build --packages-select packing_interfaces packing_planner pack_control_sim
```

## 2. 로봇 없이 확인 (1분)
```bash
cd ~/cobot2/ws/src/packing_planner && python3 -m pytest test -q
cd ~/cobot2/ws/src/pack_control_sim && python3 -m pytest test -q
```

## 3. 가상 로봇으로 먼저 (실제 로봇 전에 반드시)
에뮬레이터 이미지가 없으면 한 번 설치 (`doosanrobot/dsr_emulator:3.0.1`, 약 484MB):
```bash
bash ~/cobot2_ws/src/doosan-robot2/install_emulator.sh
```
터미널 1:
```bash
ros2 launch pack_control_sim robot_test.launch.py 2>&1 | tee robot_test.log
```
`/pack 서버 시작 backend=dsr` 가 보이면 터미널 2:
```bash
ros2 run pack_control_sim send_order --items 빼빼로:1 오레오:1 마이쮸:1 몽쉘:1 --box ""
```
- 성공: 터미널 1 에 `결과: 전부 적재`, 계획 노드에 `적재 완료`
- `두산 API 를 못 불러와 rviz 로 대신 실행` 이 나오면 `~/cobot2_ws` 를 source 하지 않은 것

## 4. 실제 로봇 준비 (사람이 직접)
1. 작업 영역을 비운다. 비상정지 스위치 옆에 한 사람이 선다
2. 티치펜던트: 전원 → 서보 켜기 → **자동(원격) 모드** (ROS 가 명령을 보내려면 필요)
3. 상자를 놓고 위치를 잰다 (아래 5)
4. 그리퍼를 쓸 때: RG2 컴퓨트 박스 전원 · 연결 확인

## 작업대 기준 (2026-11-28 작업대 평면도 실측, `packing_planner/workbench.py`)
| 항목 | 값 (로봇 베이스 mm) |
|---|---|
| 작업대 판 | 1200 × 650, X −260 ~ 940, Y −326 ~ 324 (로봇 설치 쪽이 −X) |
| 작업면 높이 | 원형 홈 18개 34.0 ~ 36.1, 평균 **34.8** (그리퍼 끝이 판에 닿은 TCP Z). +X 쪽이 1~2mm 높음 |
| 물건 자리 | **Y− 쪽 원형 홈 위** (아래 7-B 표). 홈 간격 150mm |
| 상자 놓는 자리 | **DB `Box.corners`** (상자마다 안쪽 바닥 꼭짓점 4개, Y+ 쪽). 계획이 꼭짓점 가운데에 상자 크기를 맞춰 원점 · 방향 · 높이를 구함 |
| 홈 자세 | J (0, 0, 90, 0, 90, 0) → TCP (367.41, 3.06, 219.28) |

물건은 Y−, 상자는 Y+ 쪽이라 계획의 'Y− 영역만' 규칙은 껐다.

### 시작 시 배치 제약 (계획이 검사, 어기면 계획하지 않고 `/alert` `TABLE_LAYOUT_INVALID`)
1. 물건을 모두 작업대 판 안에 둔다
2. 물건끼리 겹치지 않게 둔다
3. 물건은 **상자 놓는 자리(모든 상자의 corners 사각형 + 10mm) 밖**에 둔다
- 끄거나 경고만: `table_check:=off` / `table_check:=warn`

DB 상자 놓는 자리 (안쪽 바닥 최소 꼭짓점, 계획이 꼭짓점으로 계산):

| 상자 | 원점 (mm) | 방향 | 바닥 높이 |
|---|---|---|---|
| 1호 B001 (211 × 180) | (457.1, 138.3) | −0.57° | 36.2 |
| 2호 B002 (260 × 170) | (414.5, 148.6) | −0.17° | 36.0 |
| 2-1호 B003 (340 × 245) | (330.7, 77.1) | −0.89° | 35.7 |

## 5. 상자 위치 → DB `Box.corners` (기본)
계획은 상자마다 DB 의 꼭짓점 4개로 놓는 자리를 정한다. 계획이 고른 상자를 그 꼭짓점에 맞춰 놓으면 된다 (`box_x` 등은 안 넣음).
DB 꼭짓점이 없거나 다른 자리에 한 번에 시험하려면 아래처럼 직접 재서 `box_x · box_y · box_z` 를 넣는다 (그러면 모든 상자가 그 자리).
계획은 **상자 안쪽 바닥의 최소 꼭짓점**(로봇 베이스 X, Y 가 가장 작은 모서리)을 상자 원점으로 쓰고,
상자 긴 변이 로봇 X 방향이라고 본다 (yaw 0).
1. 그리퍼를 오므리고 티치펜던트 조그로 그 꼭짓점 바닥에 TCP 를 댄다
2. 태스크 좌표 X, Y, Z(mm) 를 읽어 m 로 바꾼다 → `box_x:=0.xxx box_y:=0.xxx box_z:=0.0xx`
   (Z 는 그리퍼를 바닥에 댄 TCP 높이. 작업면 34.8mm 와 같은 기준. **0 으로 두면 상자 바닥 아래로 내려가려 하니 주의**)
- 계획이 어느 상자를 고를지는 주문에 따라 다르다 (빼빼로 · 마이쮸 → 1호, 3종 → 2호, 4종 → 2-1호). 시험할 상자를 그 위치에 놓는다
- 상자 위치가 도달 범위(계획 기본 724mm) 밖이면 `OUT_OF_REACH` / 계획 실패로 멈춘다

## 6. 실제 로봇 1차: 물건 없이, 그리퍼 기록만, 느리게
`mode:=real` 이면 그리퍼는 기본으로 실제 동작(`gripper:=auto` → onrobot)한다. 1차는 `gripper:=log` 로 끈다.
```bash
ros2 launch pack_control_sim robot_test.launch.py mode:=real host:=192.168.1.100 gripper:=log \
  vel:=30 acc:=30 pause:=2 2>&1 | tee robot_test.log
```
로봇이 home(관절 0, 0, 90, 0, 90, 0)으로 먼저 움직인다. 그 뒤 터미널 2 에서 **물건 1개**부터:
```bash
ros2 run pack_control_sim send_order --items 마이쮸:1 --box ""
```
- 집는 자리 위 → 내려감 → 들기 → 상자 위 → 내려놓기 순서가 맞는지, 상자 · 작업대에 부딪히지 않는지 본다
- 이상하면 **비상정지** 또는 터미널 1 Ctrl+C

## 7. 실제 로봇 2차: 그리퍼 + 실제 물건

### 7-A. 카메라 인식 결과로 (권장, 인지 시험 스크립트와 같이)
1. 물건을 작업대에 놓고, 인지 쪽 `observe_pick.py --observe` 로 관찰 · 저장 (MongoDB 에 PerceptionResult · ProductInstance)
2. 계획이 그 결과를 읽게 실행:
```bash
ros2 launch pack_control_sim robot_test.launch.py mode:=real host:=192.168.1.100 \
  vel:=30 acc:=30 pause:=2 gripper:=onrobot perception:=mongo 2>&1 | tee robot_test.log
```
- 계획 로그에 `MongoDB 인식 결과 PR_… : [P001, …]` 가 나와야 함. 몽쉘처럼 옆으로 세운 물건은 윗면 높이로 알아봄
- 오래된 인식 결과를 막으려면 계획 파라미터 `perception.max_age_s` (초)
- `observe_pick.py` 와 `/pack` 서버가 동시에 로봇을 움직이지 않게: 관찰 · 저장이 끝나고 스크립트를 종료한 뒤 launch

### 7-B. 정해진 자리에 놓고 (가짜 인지)
작업대 Y− 쪽 원형 홈 위에 물건 중심을 맞춰 놓는다 (fake_perception 자리, 로봇 베이스 mm, 긴 변이 X 방향).
키 큰 물건부터 로봇에 가까운 홈 (세워 둔 몽쉘은 이동 높이가 높아서):

| 물건 | X | Y | 놓는 법 |
|---|---|---|---|
| 몽쉘 P004 (235×202×58) | 9번 홈 274 | −74 | **옆으로 세움** (높이 202) |
| 오레오 P002 (222×52×52) | 13번 홈 275 | −218 | 눕힘 |
| 빼빼로 P001 (164×88×25) | 11번 홈 574 | −76 | 눕힘 |
| 마이쮸 P003 (126×31×12) | 15번 홈 573 | −227 | 눕힘 |

주문에 몽쉘이 없으면 다음으로 키 큰 물건부터 9 → 13 → 11 → 15 순 (예: 빼빼로 · 마이쮸 → 9, 13번 홈).
5개 이상이면 남은 홈(10, 14)에 겹치지 않게, 필요하면 90° 돌려서 둔다.

```bash
ros2 launch pack_control_sim robot_test.launch.py mode:=real host:=192.168.1.100 \
  vel:=30 acc:=30 pause:=2 gripper:=onrobot 2>&1 | tee robot_test.log
```
- 시작 로그에 `RG2 연결 (192.168.1.1), 지금 폭 … mm` 가 나와야 함 (안 나오면 `pip install pymodbus`, IP 확인)
- 집기 기본: 잡는 위치를 중심으로 **최대 110mm 로 벌리고 내려가 쥠** (쥐는 폭보다 3mm 더 닫으라고 명령하고 힘 10N 에서 멈춤 — 2026-11-28 실물 값, 40N 이면 상자가 찌그러짐)
- 손가락이 닫히는 도구 축은 `x` (2026-11-28 실물 실험). 홈에서 열고 닫아 손가락 방향을 한 번 확인
- `/pack` 서버가 시작할 때 그리퍼를 **끝까지 열고** 시작한다
- 물건마다: 110 으로 연 채 내려감 → **닫아서 쥠** → 그리퍼 상태의 '잡힘' 비트 확인. 안 잡혔으면 다시 열고 `GRASP_FAILED` 로 계획에 알림 (계획이 다시 인식해서 재계획)
- 물건 1개 → 2개 → 4종 순으로 늘린다. 쥐는 힘은 `force:=` (N)

## 8. 기록 · 그림
실행하면서 터미널 3:
```bash
python3 ~/cobot2/ws/src/test/robot_test/record_run.py run.json 600
```
끝난 뒤:
```bash
python3 ~/cobot2/ws/src/test/robot_test/draw_run.py run.json robot_test.log run.png
```
그림: ① 3D 경로와 상자 · 물건 ② 위에서 본 작업대 → 상자 ③ TCP 높이 ④ 관절 각도

## 9. 자주 나오는 문제
| 로그 | 원인 · 할 일 |
|---|---|
| `두산 API 를 못 불러와 rviz 로 대신 실행` | `~/cobot2_ws/install/setup.bash` source 안 함 / 로봇 연결 안 됨 |
| `OUT_OF_REACH` / 계획 `UNREACHABLE` | 상자 위치가 너무 멂 → 상자를 로봇 쪽으로, `box_*` 다시 재기 |
| `GRASP_FAILED … grip 감지 안 됨` | 쥐는 폭 · 힘(`force:=`) · 물건 자리(홈 중심) 확인. 잡힘 확인을 끄려면 `/pack` 서버 파라미터 `gripper.check_grip:=false` |
| `movel 실패` | 티치펜던트가 자동(원격) 모드인지, 서보 켜졌는지, 보호 정지 상태인지 |
| `RG2 연결 실패` | `pymodbus` 설치, 컴퓨트 박스 IP · 전원 |
| 계획 `UNKNOWN_PRODUCT` | DB 에 없는 상품 (몽쉘은 시드로 채움). `db_source:=seed` 로 시드만 써도 됨 |
| 아무 반응 없음 | 터미널마다 `ROS_DOMAIN_ID` 가 같은지 |

## 아직 가정값 [확인 필요]
- 작업대 물건 자리 (fake_perception) — 실제 인지 노드가 생기면 카메라 값으로 바뀜
- 상자 위치 (`box_*`) · 상자 방향 (긴 변 = 로봇 X)
- 작업면 높이 0.034 m, 도달 범위 724 mm (`finger_axis` 는 실물 실험으로 `x` 확인됨)
- 밀어 놓기(몽쉘) · 도구로 밀어 넣기 동작은 실물에서 처음 해 보는 것 → 마지막에 시험
