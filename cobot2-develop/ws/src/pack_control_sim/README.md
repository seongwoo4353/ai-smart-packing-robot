# pack_control_sim: 계획 → 제어 시뮬레이션 (RViz · 두산)

> 2026-11-27 · 계획 파트(4kdia)가 만든 **제어 파트 참고 구현**. 제어 파트 `robot_control`은 건드리지 않았다.
> `/pack` 서버가 계획의 goal을 받아 TCP 경유점을 만들고, RViz에 보여 주거나 두산 로봇(virtual · 실제)에 `movel`로 보낸다.
> 약속(필드 · 실패 이유): `packing_planner/docs/계획-제어_분담_및_주고받는_데이터.md`

## 구성

| 파일 | 하는 일 |
|---|---|
| `tcp_motion.py` | `/pack` 작업 → TCP 경유점 (두산 `posx` [mm, ZYZ deg]). ROS · 두산 미사용. 실측값은 `ControlConfig` |
| `pack_sim_server.py` | `/pack` 액션 서버. `backend:=rviz`(기본) / `dsr`. 약속 검사(`check_tasks`), 도달 범위 밖이면 실행 전 `OUT_OF_REACH`, 결과는 `make_result` |
| `send_order.py` | 마이크 없이 `/order` 보내기 (기본: 4종 1개씩, 2호) |
| `launch/pack_sim.launch.py` | 시뮬레이션 서버 + planner + 가짜 인지(4종 1개씩) + RViz |
| `rviz/pack_sim.rviz` | 상자 · 물건 · TCP 경로 (`/pack_sim/markers`), 두산 로봇 모델(`/dsr01/robot_description`) |

### 물건 하나 동작 순서

| 물건 | 경유점 |
|---|---|
| 보통 | 벌림 → `pre_grasp` → `grasp` → 쥠 → `lift` → `pre_place` → `place` → 벌림 → `retreat` |
| 밀어서 세우기 · 눕히기 (`tipped`) | 집기 → 멈춤턱 앞에 세워 놓기 → 닫은 그리퍼로 밀기 → **재인식** → 다시 잡기(`re_grasp`) → 놓기 |

높이: 이동 = max(작업대 위 가장 높은 물건, 상자 윗면) + (물건 높이 − 파지 깊이) + 80mm, 집기 = 작업면 + (높이 − 파지 깊이), 놓기 = 바닥 + (높이 − 파지 깊이) + 2mm. 파지 깊이 = min(20, 0.6 × 높이).

## 빌드 (사람이 직접)

```bash
cd ~/cobot2/ws && colcon build --packages-select packing_interfaces packing_planner pack_control_sim
```

## 실행

### 1) RViz만 (로봇 없이)
```bash
source ~/cobot2/ws/install/setup.bash
ros2 launch pack_control_sim pack_sim.launch.py
# 다른 터미널
source ~/cobot2/ws/install/setup.bash && ros2 run pack_control_sim send_order
```
RViz에서 물건이 작업대 → 상자로 옮겨지고, 빼빼로는 멈춤턱에서 밀려 세워진 뒤 들어간다.

### 2) 두산 virtual 로봇 (에뮬레이터)
```bash
# 터미널 1: 두산 (에뮬레이터 + RViz)
source ~/cobot2_ws/install/setup.bash
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=virtual model:=m0609 host:=127.0.0.1
# 터미널 2: 시뮬레이션 서버 (두산 워크스페이스 먼저, 그 위에 팀 워크스페이스)
source ~/cobot2_ws/install/setup.bash && source ~/cobot2/ws/install/setup.bash
ros2 launch pack_control_sim pack_sim.launch.py backend:=dsr rviz:=false
# 터미널 3: 주문
source ~/cobot2/ws/install/setup.bash && ros2 run pack_control_sim send_order
```
- 두산 RViz에서 Add → MarkerArray `/pack_sim/markers` (Durability: Transient Local)를 추가하면 상자 · 물건이 같이 보인다
- 두산 API를 못 불러오면 서버가 경고하고 rviz로 대신 실행한다

### 3) 실제 로봇 (주의)
`mode:=real host:=<로봇 IP>`. **먼저 아래 실측값을 넣고, 속도를 낮춰(`dsr.vel`) 빈 상자로 시험한다.**

## 제어 파트가 바꿀 곳

| 위치 | 지금 | 할 일 |
|---|---|---|
| `ControlConfig.shelf_to_base` | (0, 0, 0, 0) = 선반 원점이 로봇 베이스 | 실측 · 보정 |
| `ControlConfig.table_z_m` | 0.034 | 실측 |
| `ControlConfig.finger_axis` | `"y"` | RG2 장착 방향 실측 |
| `ControlConfig.station` | (0.40, −0.05, 0°) | 멈춤턱 실제 위치 · 미는 방향 |
| `PackSimServer._gripper` | 로그만 | RG2 명령 + 쥔 폭으로 파지 확인 |
| `PackSimServer._perceive_after_push` | 예측 위치 사용 | 인지에 재인식 요청 |
| 실행 전 검사 | 구 근사(724mm) | `ikin` + `fkin`으로 확인 → 안 되면 `IK_FAILED` |
| `PackSimServer._init_dsr` | 같은 프로세스 별도 노드 | 필요하면 워커 프로세스로 분리 (API 요약 #8) |

## 시험

```bash
cd ~/cobot2/ws/src/pack_control_sim && python3 -m pytest test/ -q            # ROS 없이: 경유점 5개
source /opt/ros/jazzy/setup.bash && source ~/cobot2/ws/install/setup.bash
python3 -m pytest test/ -q                                                   # ROS 시험 포함 6개
```

## 한계
- 충돌 · 역기구학은 보지 않는다 (구 근사 도달 범위만). 두산 virtual에서 `movel` 실패로 확인
- 밀기는 위치 제어만. 실제 넘어지는지 · 재인식 위치는 실물 시험 필요
- 상자 위치 `box_pose` (0.45, −0.30)는 가정값

## 두산 로봇 연결 시험 (2026-11-28)
가상 · 실제 M0609 로 계획 → `/pack` → movel(+ RG2) 까지 한 번에: `launch/robot_test.launch.py`.
순서 · 상자 위치 재기 · 안전 수칙 · 기록 그림은 [`ws/src/test/robot_test/README.md`](../test/robot_test/README.md).

