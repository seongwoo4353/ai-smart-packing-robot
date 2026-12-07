# robot_control 코드 구조 · 읽기 안내

> 작성: 2026-11-28 · 대상: `ws/src/robot_control/` (제어 ⑤)
> 목적: 어떤 파일이 무엇을 하는지, 한 번 집을 때 코드가 어떤 순서로 불리는지, **중간 확인(검사)이 어디서 무엇을 막는지**를 한 장으로 본다.
> 두산 API 이름은 [협동2_두산API_요약.md](협동2_두산API_요약.md) 와 같은 이름으로 적었다.

---

## 0. 한 줄 요약

**"물건 정보 → 자세 계산 → 검사 → 단계 목록 → 두산 API 호출"** 다섯 칸이 전부다.
실행 프로그램(`pick_test`, `pack_server`)은 이 다섯 칸을 **어디서 물건 정보를 받느냐**만 다르게 이어 붙인다.

```
 물건 정보            자세 계산                검사                 단계 목록             두산 API
 ─────────          ───────────            ──────              ──────────          ─────────
 robot.yaml    ┐                          dsr_safe            motion_steps          robot.py
 카메라 스캔    ├─▶ ItemSpec ─▶ grasp_geometry ─▶ (높이·범위·IK) ─▶ (Step 목록) ─▶ executor ─▶ movej / movejx / movel
 인지 서비스    │      (task.py)   PickPlaceTask                                          gripper.py
 /pack goal    ┘                 (자세 6개)                                               set_modbus_output
```

---

## 1. 실행 프로그램 4개 (`ros2 run robot_control ...`)

| 명령 | 파일 | 물건 정보 출처 | 로봇 | 언제 쓰나 |
|---|---|---|---|---|
| `pick_test` | `pick_test.py` | `source:=config` (robot.yaml) · `perception` (인지 서비스) · `camera` (손목 카메라 직접) | 움직임 (`dry_run:=true` 면 계획만 출력) | 실물 집기 시험 |
| `pack_server` | `pack_server.py` | 계획 노드가 보낸 `/pack` goal | 기본 dry run | 계획과 연결 |
| `go_home` | `tools.py` | — | home 으로만 | 시작 · 복구 |
| `ik_check` | `tools.py` | robot.yaml | 안 움직임 | 자세마다 해 공간 0~7 이 풀리는지 |

프로그램 하나가 ROS 노드 **1개**(`create_dsr_node`, namespace `dsr01`)를 만들고, 카메라 구독 · RViz 발행 · 인지 서비스 호출은 그 노드에 붙는다 (따로 노드를 만들지 않음).

---

## 2. 파일 지도 (아래 층이 위 층을 받쳐 줌)

읽는 순서도 **⓪ → ④** 가 쉽다.

### ⓪ 계산만 (ROS · 로봇 없음, pytest 로 다 시험됨)

| 파일 | 핵심 | 읽을 곳 |
|---|---|---|
| `task.py` | 데이터 3개. **`ItemSpec`**(물건: 이름 · 크기 · 중심 · yaw) · **`PlaceTarget`**(놓을 자리) · **`PickPlaceTask`**(자세 6개 + 벌림 · 쥐는 폭) | 클래스 정의만 보면 됨 |
| `grasp_geometry.py` | `build_pick_place_task()` : 물건 + 놓을 자리 → **자세 6개**(pre_grasp · grasp · lift · pre_place · place · retreat) | 이 함수 하나가 "어디로 내려가나" 를 다 정함 |
| `motion_steps.py` | 자세 6개 → **Step 목록**(movej · movejx · movel · open · grip) | `pick_place_steps()` (3장 참고) |
| `transforms.py` · `reach.py` | posx ↔ 4×4 행렬, 팔이 닿는 거리 | 필요할 때만 |
| `box_layout.py` | 상자 크기 · 꼭짓점 · 바닥 높이 | |
| `perception_adapter.py` | 인지 메시지 → `ItemSpec` | |
| `config.py` | `config/robot.yaml` 읽기 | |

### ① 로봇 · 그리퍼 (두산 API 를 부르는 유일한 곳)

| 파일 | 하는 일 | 부르는 두산 API |
|---|---|---|
| `robot.py` `DoosanRobot` | 이동 · 현재 자세 · IK · 정지 | `set_tcp` · `get_tcp` · `movej` · `movejx` · `movel` · `get_current_posx(ref=DR_BASE)` · `ikin` · `fkin` · `get_current_solution_space` · (힘 놓기) `set_ref_coord` · `task_compliance_ctrl` · `set_desired_force` · `check_force_condition` · `release_force` · `release_compliance_ctrl` · 정지는 `motion/move_stop` 서비스 |
| `gripper.py` | RG2 벌리기 · 쥐기 · 폭 읽기 | `add_modbus_signal` · `set_modbus_output` · `get_modbus_input` (또는 `set_digital_output`, 가상) |
| `executor.py` | Step 을 하나씩 robot · gripper 에 보냄 | (직접 안 부름) |
| `dsr_safe.py` | 움직이기 **전** 검사 + 두산 반환값 해석 (`dsr_ok`, `force_condition_met` = `0` 이 만족) | `ikin` / `fkin` 을 함수로 받아서 씀 |

`robot.py` 의 메서드 이름 ↔ 두산 API:

| 우리 코드 | 두산 API | 쓰는 곳 |
|---|---|---|
| `move_joints_to(posj)` | `movej` | 거점(hub) 이동 |
| `move_joint_to(posx)` | `movejx` | 접근점 · 촬영 자세 (관절 보간, 경로는 곡선) |
| `move_line_to(posx, vel)` | `movel` | 내려가기 · 들기 (수직 직선) |
| `lower_until_contact()` | `task_compliance_ctrl` + `set_desired_force` + `check_force_condition` | `place_force:=on` 일 때만 |
| `stop()` | `MoveStop` 서비스 | 취소 · 오류 |

### ② 카메라

| 파일 | 하는 일 |
|---|---|
| `wrist_camera.py` | 깊이 · 컬러 · camera_info **구독**, `capture()` 로 한 장 받기 |
| `vision_refine.py` | 깊이 → BASE 점 (Hand-Eye `T_gripper2camera` + 찍은 순간 TCP, `z_correction_mm` 31 더함), 촬영 자세 계산 |
| `camera_scan.py` | YOLO 마스크 → 점 → 위에서 본 지도 → `minAreaRect` → 중심 · yaw · 높이, 작업대 높이 재기 |
| `scan_runner.py` | 관찰 자세 이동 → 안정 프레임 기다림 → `camera_scan` → 사진 저장 |
| `scan_viz.py` | RViz 로 `/robot_control/scan_cloud` · `scan_markers` 발행 |
| `perception_client.py` | 인지 `PerceptionObjects` 서비스 호출 |

### ③ 계획 연결 · 기록

| 파일 | 하는 일 |
|---|---|
| `pack_plan.py` | `/pack` goal → 상자 확인 → 물건마다 `ItemSpec` · `PlaceTarget` → `PickPlaceTask` 목록 (`plan_goal`) |
| `pack_result.py` | 실패 사유 코드 (`REASONS`), `make_result` (완료 목록 · 실패 물건 · 단계) |
| `run_log.py` | `run_log/<날짜>.log` 에 실행 한 줄씩 |

### ④ 프로그램

| 파일 | 하는 일 |
|---|---|
| `pick_test.py` | 물건 정보 받기 → 계획 출력 → 하나씩 실행 · 요약 (`main`) |
| `pack_server.py` | `/pack` 액션 서버. `PackServer`(ROS 쪽) · `GoalRunner`(실행) · `StepWatcher`(feedback · 취소 · 시간 초과) |
| `tools.py` | `go_home`, `ik_check` |

---

## 3. 물건 하나 집어 놓기 — Step 순서 (`motion_steps.pick_place_steps`)

`stage` 열이 계획에 보내는 feedback · 실패 단계 이름이다.

| # | Step | 두산 API | stage |
|---|---|---|---|
| ⓐ | 그리퍼 벌리기 (쥐는 폭 + 30) | `set_modbus_output` | pre_grasp |
| ⓐ | 집는 거점 | `movej` | pre_grasp |
| ① | 물건 위 접근점 | `movejx` | pre_grasp |
| ② | 감속점 (잡는 높이 위) | `movel` | grasp |
| ③ | 잡는 높이 (천천히) | `movel` | grasp |
|   | 잡기 (쥐는 폭 − 2) · 폭 확인 | `set_modbus_output` · `get_modbus_input` | grasp |
| ④ | 천천히 들기 → 접근점까지 | `movel` × 2 | lift |
| ⓑ | (거점이 다르면) 집는 거점 → 놓는 거점 | `movej` × 2 | pre_place |
| ⑤ | 놓을 곳 위 접근점 | `movejx` | pre_place |
| ⑥ | 놓기 시작점 | `movel` | place |
| ⑦ | 놓는 높이 (위치 제어) 또는 닿을 때까지 (힘 제어) | `movel` 또는 힘 제어 | place |
| ⑧ | 그리퍼 열기 | `set_modbus_output` | place |
| ⑨ | 천천히 빠지기 → 접근점까지 | `movel` × 2 | retreat |
| ⓒ | 놓는 거점 | `movej` | retreat |

**카메라 보정(`vision:=on`)** 이면 ①이 "👁 촬영 자세(`movejx`)" 로 바뀌고, 찍은 뒤 위치 · yaw 를 고친 `PickPlaceTask` 를 다시 만들어 "보정된 접근점(`movel`)" 부터 이어간다 (`look_steps` → `after_look_steps`).

**쥔 채 실패하면** `put_back_steps` : 집었던 자리로 돌아가 2 mm 위에서 놓고 보고한다 (계획과의 약속).

---

## 4. 중간 확인(검사) 전부 — 어디서 · 무엇을 · 걸리면

검사가 많아 보이지만 **"움직이기 전"** 과 **"움직이는 중"** 두 종류뿐이다.

### 4-1. 움직이기 전 (실패하면 로봇은 안 움직임)

| 순서 | 검사 | 파일 · 함수 | 기준 (robot.yaml) | 걸리면 |
|---|---|---|---|---|
| 1 | goal 상자가 실측 상자인가 | `pack_plan.box_size_mismatch` | `pack.box_size_tol_mm` 10 | ABORTED "상자 불일치" (B2 시험) |
| 2 | 지원하는 놓기인가 (`tipped`, `place_method`) | `pack_plan.pick_item_spec` | — | ABORTED "UNSUPPORTED" |
| 3 | 계획 쥐는 폭 vs 우리 계산 | `pack_plan.width_warnings` | `pack.grip_width_warn_mm` 3 | **경고만** |
| 4 | 벌리면 옆 물건에 손가락이 닿나 | `grasp_geometry.fingers_clear_on_table` | 손가락 두께 · 폭 | 벌림을 쥐는 폭 + 20 으로 줄임 |
| 5 | 벌림 · 쥐는 폭 범위 | `grasp_geometry` | `max_open_mm` 110 · `min_grip_mm` 5 | GraspError |
| 6 | 자세 6개가 안전한가 (**손끝** 높이 · 아래 보기 · 거리) | `dsr_safe.check_task` → `pose_problems` | `z_above_table_min_mm` 3 · `tool_down_tol_deg` 5 · `reach_min/max_mm` 200 / 730 | SafetyError (OUT_OF_REACH 등) |
| 7 | 역기구학이 풀리나 (`ikin` → `fkin` 되돌려 비교) | `dsr_safe.check_task_ik` · `robot.check_reachable` | — | OUT_OF_REACH |

`pack_server` 는 1~7 을 **물건 전부** 먼저 해 보고, 처음 걸리는 물건 **앞까지만** 실행한 뒤 보고한다.

### 4-2. 카메라 (`source:=camera` 또는 `vision:=on`)

| 검사 | 파일 | 기준 | 걸리면 |
|---|---|---|---|
| 카메라 영상 3 종을 받았나 | `wrist_camera.capture` | `capture_timeout_s` 3 | VISION_FAILED |
| 모든 물건이 화면 안 + 5 장 연속 같은 목록 | `camera_scan.frame_ready` · `frame_signature` | `edge_margin_px` 10 · `stable_frames` 5 · `max_frames` 40 | 40 장 안에 안 되면 실패 ("cut at edge") |
| 아는 물건 이름인가 | `camera_scan.scan_items` | `product_aliases` | UNKNOWN_PRODUCT → 그 물건 제외 |
| 깊이 점이 충분한가 | `measure_detection` | `min_points` 200 | 제외 |
| 잰 크기 · 높이 vs robot.yaml | `scan_items` | `size_tol_mm` 30 · `height_tol_mm` 20 | 제외 |
| 작업대 높이 (Hand-Eye 확인) | `measure_table` | 설정 34.5 와 비교 | **안내만** (`z_correction_mm` 고치라고) |
| (보정 모드) 인지 값과 카메라 값 차이 | `vision_refine.refine_item` | `max_offset_mm` 30 · `max_yaw_diff_deg` 20 · `max_size_diff_mm` 25 | VISION_MISMATCH → 안 집고 위로 |

### 4-3. 움직이는 중

| 검사 | 파일 | 기준 | 걸리면 |
|---|---|---|---|
| 두산 이동 반환값 | `robot._check` (`dsr_ok`) | 0 이상 성공 | MotionError → 정지 |
| 쥔 뒤 폭 | `executor.grip_and_check` · `gripper.grip_ok` | `grip_check_tol_mm` 8 | **지금은 `warn` = 경고만** (폭을 0.0 으로 읽는 문제) |
| 힘 놓기 닿음 | `robot.lower_until_contact` | `contact_force_n` 3 · `max_extra_travel_mm` 15 | 안 닿으면 실패 |
| 취소 요청 | `pack_server.StepWatcher` | Step 사이마다 확인 | 정지 → CANCELED (B3 시험) |
| 시간 초과 | `StepWatcher` | `pack.timeout_s` 280 | TIMEOUT (B4 시험) |

---

## 5. 두 프로그램의 흐름

### `pick_test` (`pick_test.main`)

```
파라미터 읽기 (source · item · target · dry_run · vision ...)
  └ plan_from_source / plan_from_camera  → 물건 목록 (ItemSpec)
  └ plan_picks                           → PlannedPick (task + steps), 거절 목록   ← 검사 4-1 의 4~7
  └ print_plan                           → 화면에 계획 출력  (dry_run 이면 여기서 끝)
  └ run_on_robot
        robot.prepare (set_tcp) → 물건마다 execute_pick
              vision 이면 run_one_with_vision (촬영 → 보정 → 이어서)
              아니면 run_one (steps 그대로 executor)
              실패하면 recover_above (위로 빠짐)
  └ run_summary → run_log
```

### `pack_server` (`PackServer.execute`)

```
계획 노드 ── goal(PackingPlan) ──▶ 항상 수락
  └ plan_goal (pack_plan)        → 상자 확인 · 물건마다 작업          ← 검사 4-1 의 1~7
  └ GoalRunner.run
        물건마다 steps → executor  (Step 마다 StepWatcher)
             ├ feedback(현재 물건 · 완료 수 · stage) ──▶ 계획 노드
             ├ 취소 → robot.stop
             └ 쥔 채 실패 → _put_back
  └ make_result (pack_result) ── result ──▶ 계획 노드
```

---

## 6. 처음 읽을 때 추천 순서 (30 분)

1. `task.py` — 데이터 3개가 무엇을 들고 있는지 (10 분)
2. `motion_steps.py` 의 `pick_place_steps` 아래 함수들 — 3장 표와 같이 보기 (5 분)
3. `grasp_geometry.build_pick_place_task` — 자세 6개의 z 가 어떻게 나오는지 (5 분)
4. `robot.py` 의 `move_*` 메서드 — 두산 API 로 어떻게 바뀌는지 (5 분)
5. `pick_test.main` → `run_one` — 위가 어떻게 이어지는지 (5 분)

카메라 · 계획 연결(`camera_scan`, `pack_plan`, `pack_server`)은 그 다음에 필요한 것만.

---

## 7. 지금 알고 있는 어색한 점 (동작은 정상)

- `pack_server` · `pack_plan` · `tools` 가 `pick_test` 에서 공통 함수(`apply_overrides`, `declare_params`, `as_switch`, `make_camera`, `plan_pick_tests`)를 가져다 쓴다 → `pick_test` 를 고치면 다른 프로그램도 영향. 공통 모듈로 빼면 경계가 분명해짐 (미정)
- 그리퍼 폭 확인이 `warn` 이라 잡기 실패를 모른다 (트러블슈팅 C1)
- 취소 때는 쥔 물건을 내려놓지 않고 그 자리에 선다 (`holding=True` 로 보고) — 계획과 맞출지 미정
