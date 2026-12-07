# robot_control 코드 구조 · 돌아가는 과정

> 갱신: 2026-11-29 21시 (처음 작성 11-28 밤) · 대상: 작업 폴더 `ws/src/robot_control/` (develop #42 + 작업 폴더 변경)
> 목적: ① 파일마다 무엇을 하는지 ② **계획 `/pack` goal 이 들어와서 로봇이 움직이고 결과가 나갈 때까지** 함수가 어떤 순서로 불리는지 ③ 중간 검사가 어디서 무엇을 막는지
> 링크(`파일:줄`)를 누르면 VSCode 에서 그 줄이 열린다. 두산 API 이름은 [협동2_두산API_요약.md](협동2_두산API_요약.md) 와 같다.
> 함께 보기: 단독 집기 시험 투어 [robot_control_빼빼로집기_코드투어.md](robot_control_빼빼로집기_코드투어.md) · 계획 파트용 [계획파트_연결안내.md](../../ws/src/robot_control/docs/계획파트_연결안내.md)

---

## 0. 큰 그림

```
            (UI · 음성)  주문
                 │
          ┌──────▼───────┐  /perception/objects   ┌──────────────┐
          │ 계획 planner │ ◀───────────────────── │ 인지 perception│ ← 우리 camera_scan · robot.yaml 을 불러 씀
          └──────┬───────┘                        └──────────────┘
                 │ /pack goal (물건 하나씩, PackingPlan)
          ┌──────▼──────────────────────────────── robot_control ──────────────────────┐
          │ pack_server ─▶ pack_plan(goal → 자세 · 단계, 미리 검사) ─▶ GoalRunner(실행)   │
          │                                                         └─▶ executor ─▶ robot.py · gripper.py ─▶ 두산 M0609 · RG2
          └──────┬──────────────────────────────────────────────────────────────────────┘
                 │ feedback (물건 · 단계) · result (성공 목록 · 실패 물건 · 이유 · 쥐고 있는지)
                 ▼
               계획 → (성공) /db/save_run → DB   (실패) 재인식 · 재계획
```

**한 줄**: goal 을 받으면 **먼저 전부 계산 · 검사(`pack_plan`)** 하고, 되는 물건만 **순서대로 실행(`GoalRunner`)** 하며 단계마다 보고하고, 끝나면 약속된 형식으로 결과를 돌려준다.

## 1. 실행 프로그램 (`ros2 run robot_control …`)

| 명령 | 파일 | 언제 | 로봇 |
|---|---|---|---|
| **`pack_server`** | `pack_server.py` | **계획과 연결 (통합)** | 기본 dry_run (안 움직임). `-p dry_run:=false` |
| `pick_test` | `pick_test.py` | 계획 없이 단독 시험: `source:=config · perception · camera`, `target:=table · box`, `grip_debug` | 움직임 (`dry_run:=true` 면 계획만) |
| `go_home` · `ik_check` | `tools.py` | home 이동 · 자세별 역기구학 확인 | home 만 · 안 움직임 |

## 2. 파일 지도 (아래 층이 위 층을 받침, 25 개 · 약 4,850 줄)

| 층 | 파일 (줄 수) | 하는 일 |
|---|---|---|
| **④ 프로그램** | `pack_server.py` (368) | `/pack` 액션 서버 · `GoalRunner`(실행) · `StepWatcher`(보고 · 취소 · 시간) |
| | `pick_test.py` (527) | 단독 시험 + **다른 파일이 같이 쓰는 함수들**(`execute_pick`, `plan_picks`, `declare_params` …) |
| | `tools.py` (86) | `go_home`, `ik_check` |
| **③ 계획 연결** | `pack_plan.py` (382) | goal → 상자 좌표 · 물건 · 놓을 자리 · 자세 6개 · 단계 목록, **미리 검사** |
| | `pack_result.py` (109) | 실패 정보(`PackFailure`), 이유 코드 변환, 결과 만들기(`make_result`, 계획 규칙과 같음) |
| | `run_log.py` (65) | 실행 기록 `run_log/<날짜>.log` |
| **② 카메라** | `camera_scan.py` (274) · `scan_runner.py` (162) · `scan_viz.py` (126) | YOLO 마스크 → 포인트클라우드 → 중심 · yaw (인지 노드도 씀) · 관찰 자세 촬영 · RViz |
| | `vision_refine.py` (276) · `wrist_camera.py` (103) · `perception_client.py` (42) | 깊이 → BASE 점 · 집기 직전 보정 · 카메라 구독 · 인지 서비스 |
| **① 로봇** | `robot.py` (376) | **두산 API 를 부르는 곳** (`movej` · `movejx` · `movel` · `ikin` · 힘 제어 · `MoveStop` · `get_tool_force`) |
| | `gripper.py` (198) | RG2 (`set_modbus_output` · `get_modbus_input` · 디지털 · 가상) |
| | `executor.py` (64) | 단계(Step)를 종류별로 robot · gripper 에 보냄 |
| | `dsr_safe.py` (171) | 움직이기 전 안전 검사 · 두산 반환값 해석 |
| **⓪ 계산** | `grasp_geometry.py` (323) | 물건 + 놓을 자리 → 자세 6개 (손끝 보정 · 벌림 · 물건별 올림) |
| | `motion_steps.py` (293) | 자세 → 단계 목록 (거점 · 접근점 · 수직 통로, 밀기 단계, 내려놓기) |
| | `push.py` (173) | 밀기 계산 (방향 · 물건별 힘 · 판정) — **아직 실행 흐름에 연결 안 됨** |
| | `grip_probe.py` (110) | 쥐는 동안 팔 힘 기록 (`pick_test -p grip_debug:=true`) |
| | `task.py` · `transforms.py` · `reach.py` · `box_layout.py` · `perception_adapter.py` · `config.py` | 데이터 묶음 · 좌표 변환 · 팔 도달 높이 · 상자 · 인지 메시지 변환 · 설정 읽기 |

## 3. `/pack` goal 이 들어와서 결과가 나갈 때까지

### 3-1. 서버 시작 — [`pack_server.main`](../../ws/src/robot_control/robot_control/pack_server.py#L305)

```
main
 ├ setup_dr_init → rclpy.init → 노드 2 개
 │    pack_server       : 액션 서버 (MultiThreadedExecutor → 실행 중에도 취소 요청을 받음)
 │    pack_server_dsr   : 두산 API 전용 (DSR_ROBOT2 가 스스로 spin 하므로 executor 에 안 넣음)
 ├ dry_run 이면  GoalRunner(로봇 없음)
 └ 아니면       _ready_robot (L352): DoosanRobot → make_gripper → (vision 이면 카메라)
                 → robot.prepare (서비스 대기 · set_tcp) → gripper.setup (Modbus 신호 등록) → move_home (movej)
```

### 3-2. goal 받기 — [`PackServer.execute`](../../ws/src/robot_control/robot_control/pack_server.py#L232)

```
execute(goal_handle)
 ├ 다른 goal 실행 중이면 바로 abort (한 번에 하나)
 ├ plan_goal(plan, cfg)          ← 3-3: 전부 계산 · 미리 검사 (로봇 안 움직임)
 │    로그: "상자: B003 → plan (…)", 경고는 "[계획 확인] …", 미리 검사 실패는 "앞 k 개만 실행"
 ├ GoalRunner.run(goal, 취소됐나?, send_feedback)   ← 3-4: 실제 실행
 ├ _record → run_log 한 줄
 ├ 결과 상태: 취소 → canceled() · 성공 → succeed() · 실패 → abort()   (goal 은 거부하지 않음)
 └ _go_home: 취소가 아니면 home (movej)
```

### 3-3. 계산 · 미리 검사 — [`pack_plan.plan_goal`](../../ws/src/robot_control/robot_control/pack_plan.py#L316)

```
plan_goal
 ├ GoalItem.from_msg (L60)       : PackingItem → 내부 값 (m → mm, 쿼터니언, 벌림 · 무게중심 점 …)
 ├ instance_id 중복이면 실패
 ├ box_frame_for (L141)          : 상자 좌표 (상자 안 바닥 모서리 원점 → BASE)
 │    plan 모드(기본): goal box_pose · box_inner_mm, 벽 윗면 = max(계획 + 5, 실측)
 │                    robot.yaml 실측과 모서리 10 mm · yaw 0.5° 넘게 다르면 경고
 │    config 모드   : robot.yaml 실측 상자
 ├ 상자 검사: plan 모드 plan_box_problem (L180, 크기 > 0) / config 모드 box_size_mismatch (L205)
 ├ _convert_all → pick_item_spec (L222) : 물건마다 ItemSpec
 │    tipped · place_method → UNSUPPORTED, 모르는 상품 → UNKNOWN_PRODUCT
 │    크기 = robot.yaml items, 위치 · 방향 = goal pick_pose, 쥐는 변 = goal grip_axis_on_object
 └ 물건마다 (넣는 순서대로)
      width_warnings (L292)         : 계획 쥐는 폭 vs robot.yaml 폭 → 경고만
      place_target_for (L261)       : 상자 안 자리 → BASE 놓을 자리, 손가락 닫힘 방향
      local_obstacle_top_mm         : 아직 작업대에 남은 옆 물건 높이
      approach_open_for (L274)      : 집으러 갈 벌림 (계획 값, 옆 물건에 닿으면 줄임)
      build_pick_place_task (grasp_geometry L175) : 자세 6 개 (pre_grasp · grasp · lift · pre_place · place · retreat)
      check_task (dsr_safe L101)    : 손끝 높이 · 아래 보기 · 거리 · 팔 높이 한도
      pick_place_steps (motion_steps L225) : 단계 목록
      (vision 이면) add_look_pose   : 집기 직전 촬영 자세
      → 처음 안 되는 물건에서 멈춤: 앞 물건들은 picks, 그 물건은 failure
```

### 3-4. 실행 — [`GoalRunner.run`](../../ws/src/robot_control/robot_control/pack_server.py#L116)

```
run(goal)
 └ 물건마다
      StepWatcher (L59) : 단계 실행 직전마다 ① 취소 요청? → Canceled ② 280 초 넘음? → PackTimeout
                          ③ 단계 이름(stage) 이 바뀌면 feedback ④ 잡은 뒤 ~ 상자에서 열기 전 = holding
      _run_pick (L156)
        dry_run: 단계 이름만 로그
        실물   : pick_test.execute_pick (L367)
                   robot.check_reachable  (자세 6개 ikin → fkin)
                   (vision 이면) 촬영 → 위치 보정 → 다시 계산
                   executor.execute_steps (L16) → run_step (L31)
                      movej → robot.move_joints_to  → DSR movej
                      movejx → robot.move_joint_to  → DSR movejx
                      movel → robot.move_line_to    → DSR movel (ref=DR_BASE)
                      open → gripper.open           → set_modbus_output
                      grip → grip_and_check (L50)   → set_modbus_output · get_modbus_input (지금 폭 0.0 → 경고만)
      실패하면 멈춤 (뒤 물건은 안 함)
 ├ 미리 검사에서 안 된 물건이 있으면 그것이 실패 물건
 ├ 쥔 채 실패 (취소 아님) → _put_back (L173): 집은 자리에 내려놓고 holding_item = False
 └ make_result (pack_result L72): 성공 목록(앞부분) · 실패 물건(성공한 다음) · 단계 · 이유 코드 · holding
```

### 3-5. 물건 1 개 단계 (`pick_place_steps`)

| # | 단계 | 두산 API | stage |
|---|---|---|---|
| ⓐ | 그리퍼 벌리기 → 집는 거점 `table_hub` → 물건 위 접근점 | open · `movej` · `movejx` | pre_grasp |
| ② ③ | 감속점 → 잡는 높이 → 쥐기 | `movel` × 2 · grip | grasp |
| ④ | 천천히 들기 → 접근점 | `movel` × 2 | lift |
| ⓑ | 집는 거점 → 놓는 거점 `box_hub` | `movej` × 2 | pre_place |
| ⑤ ~ ⑧ | 놓을 곳 위 접근점 → 시작점 → 놓는 높이(위치 제어 또는 힘 제어) → 열기 | `movejx` · `movel` × 2 · open | place |
| ⑨ ⓒ | 천천히 빠지기 → 접근점 → 놓는 거점 | `movel` × 2 · `movej` | retreat |

### 3-6. 이유 코드 → 계획 (`pack_result.REASON_MAP`)

| 제어 안의 코드 | 계획에 가는 `reason_code` | 계획 처리 |
|---|---|---|
| `IK_FAILED` · `UNSAFE_POSE` | `IK_FAILED` | 그 자리를 막고 재계획 |
| `OUT_OF_REACH` | `OUT_OF_REACH` | 그 자리를 막고 재계획 |
| `GRASP_FAILED` · `VISION_FAILED` · `VISION_MISMATCH` | `GRASP_FAILED` | 다시 인식 → 재계획 |
| `UNSUPPORTED` · `UNKNOWN_PRODUCT` · 상자 문제 · 취소 · 두산 이동 실패 | `ABORTED` | 다시 인식 → 재계획 (같은 계획이 또 오면 또 거절) |
| 280 초 | `TIMEOUT` | 다시 인식 → 재계획 |

## 4. 단독 시험 `pick_test` 과정 (요약)

```
main → (camera 면) make_robot → plan_from_camera (관찰 자세 → YOLO → 5 장 연속 → camera_scan)
     → plan_picks (자세 6개 · 안전 검사 · 단계) → print_plan → (dry_run 이면 끝)
     → run_on_robot: gripper.setup → home → 물건마다 run_one / run_one_with_vision → execute_steps → home
```
자세한 투어: [robot_control_빼빼로집기_코드투어.md](robot_control_빼빼로집기_코드투어.md)

## 5. 중간 검사 전부

| 언제 | 검사 | 파일 · 함수 | 걸리면 |
|---|---|---|---|
| goal 받을 때 | 다른 goal 실행 중 | `execute` | ABORTED |
| | instance_id 중복 | `plan_goal` | ABORTED |
| | 상자: plan 모드 크기 > 0 / config 모드 실측 상자와 일치 | `plan_box_problem` · `box_size_mismatch` | ABORTED (pre_place) |
| | 상자 좌표가 실측과 다름 (10 mm · 0.5°) | `frame_differences` | **경고만** |
| | tipped · place_method | `pick_item_spec` | UNSUPPORTED |
| | 계획 쥐는 폭 vs robot.yaml (3 mm) | `width_warnings` | **경고만** |
| | 벌리면 옆 물건에 닿음 | `approach_open_for` | 벌림을 줄이고 경고 |
| | 벌림 · 쥐는 폭이 RG2 범위 밖 | `grasp_geometry` | ABORTED (pre_grasp) |
| | 손끝 높이 · 아래 보기 · 거리 200 ~ 730 · 팔 높이 한도 | `dsr_safe.check_task` · `reach.max_tcp_z_mm` | IK_FAILED / OUT_OF_REACH |
| 실행 직전 | 자세 6개 `ikin` → `fkin` | `robot.check_reachable` | IK_FAILED |
| (vision) | 물건이 그 자리에 있나 · 30 mm 넘게 달라졌나 | `vision_refine` | GRASP_FAILED |
| 단계마다 | 취소 · 280 초 | `StepWatcher` | CANCELED · TIMEOUT |
| 움직일 때 | 두산 반환값 음수 | `robot._check` | ABORTED (MotionError) |
| 쥔 뒤 | 폭 ± 8 mm | `grip_and_check` | **지금 경고만** (`grip_check_mode: warn`, 폭 0.0 문제) |

## 6. 설정 (`config/robot.yaml`) 중 자주 보는 곳

| 묶음 | 키 | 지금 값 |
|---|---|---|
| `pack` | `box_frame` · `box_mismatch_warn_mm` · `box_yaw_warn_deg` · `plan_wall_top_margin_mm` · `timeout_s` · `put_back_on_failure` · `home_after_goal` | plan · 10 · 0.5 · 5 · 280 · true · true |
| `items.<종류>` | `size_mm` · `grip_force_n` · `grip_squeeze_mm` · `grasp_raise_mm` · `push_force_n` | 빼빼로 160 × 89 × 25 · 8 N · 2 · 0.5 · 3 N / 오레오 220 × 52 × 50 · 6 N |
| `gripper` | `mode` · `grip_check_mode` · 손끝 보정(`finger_length_closed_mm` · `pick_compensation`) | virtual(통합 launch 가 실물이면 modbus) · warn · 206 · open |
| `box` · `other_boxes` | B003 · B001 · B002 실측 (plan 모드에서는 비교용) | |
| `camera_scan` | `model_path` · `observe_posx` · `stable_frames` | v8 · (568.2, −108.3, 287.6, …) · 5 |
| `push` | 미는 힘 · 판정 기준 | 모두 [추정] |

## 7. 아직 안 된 것 · 알려진 문제

- **밀기 미연결**: `push.py` · `push_place_steps` 는 있으나 `/pack` 흐름에서 안 씀 (계획 0 mm 배치를 맞추려면 연결 필요, 팀 결정)
- **쥐기 실패를 모름**: 그리퍼 폭 0.0 → `grip_check_mode: warn`
- **빼빼로 쥐기 실패** (닫다가 옆면에서 멈춤, +13 N)
- **pack_plan 리뷰 지적 (11-29, 미수정)**: plan 모드에서 크기만 같은 다른 상자를 실측으로 매칭 · 실측과 큰 차이도 경고만 · 계획 임시 상자 자리(바닥 0) 못 거름 · 물건이 상자 안인지 제어가 안 봄 · 정규화 안 된 쿼터니언
- `pick_test.py` 가 프로그램이면서 공용 함수 모음 → 나중에 분리 후보

## 8. 처음 읽는 순서 (40 분)

1. 0 장 그림 + 3-2 `execute` (5 분)
2. `pack_plan.plan_goal` (L316) → `box_frame_for` (L141) → `pick_item_spec` (L222) (15 분)
3. `pack_server.GoalRunner.run` (L116) · `StepWatcher` (L59) (10 분)
4. `executor.run_step` → `robot.move_line_to` (두산 API 로 바뀌는 곳) (5 분)
5. `pack_result.make_result` (5 분)
