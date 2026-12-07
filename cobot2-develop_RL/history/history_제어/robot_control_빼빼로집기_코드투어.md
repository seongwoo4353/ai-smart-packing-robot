# 빼빼로 집기 코드 투어 — `ros2 run` 부터 손가락이 쥘 때까지

> 작성: 2026-11-29 · 줄 번호 기준: 이날의 `ws/src/robot_control/` (코드를 고치면 줄 번호가 어긋남)
> 같은 내용의 VSCode 투어: [`.tours/feature-explainer-pepero-camera-pick.tour`](../../.tours/feature-explainer-pepero-camera-pick.tour)
> 전체 구조 · 검사 목록: [robot_control_코드구조_읽기안내.md](robot_control_코드구조_읽기안내.md)
>
> 링크(`파일:줄`)를 누르면 VSCode 에서 그 줄이 열린다.

---

## 0. 무엇을 따라가나

11-28 17:37 빼빼로를 성공한 실행:

```bash
~/.venvs/yolo/bin/python -m robot_control.pick_test --ros-args \
  -p source:=camera -p item:=pepero -p dry_run:=false
```

```
 ① 준비          ② 보기                         ③ 계산                      ④ 움직이기
 ─────────      ──────────────────────        ──────────────────         ──────────────────────
 DR_init        관찰 자세 movejx                자세 6개 (손끝 보정)          벌리기 (Modbus)
 노드 만들기  ─▶  카메라 · YOLO 5장 연속   ─▶     안전 검사 (손끝 높이)    ─▶   movej → movejx
 set_tcp        포인트클라우드로 중심 · yaw       단계 목록                    movel → movel (천천히)
                                                                          쥐기 (Modbus)
 1 ~ 3 단계      4 ~ 7 단계                      8 ~ 10 단계                 11 ~ 15 단계
```

- 두산 API 를 실제로 부르는 파일은 `robot.py` · `gripper.py` 둘뿐. 나머지는 계산 · 순서 정하기
- robot.yaml `vision.enabled: false` 라 이 실행은 관찰 자세에서 **한 번만** 찍는다 (물건마다 다시 찍지 않음)

---

## ① 준비

### 1. 시작: DR_init 먼저 — [pick_test.py:447](../../ws/src/robot_control/robot_control/pick_test.py#L447)

```python
setup_dr_init(robot_id, cfg['robot']['model'])     # DR_init.__dsr__id = 'dsr01', __dsr__model = 'm0609'
rclpy.init(args=args)
node = create_dsr_node('pick_test', robot_id)      # 451 줄
```

- `main()` 이 불리면 가장 먼저 `DR_init` 값을 넣는다
- **왜 먼저?** `DSR_ROBOT2` 는 import 하는 순간 `DR_init` 을 읽는다. 순서가 바뀌면 다른 로봇 이름으로 서비스를 찾다가 멈춘다. 그래서 `import DSR_ROBOT2` 는 이 뒤 (`robot.py` 안) 에서만 한다
- `create_dsr_node` ([robot.py:106](../../ws/src/robot_control/robot_control/robot.py#L106)) 가 `dsr01` 네임스페이스 노드를 만들고 `DR_init.__dsr__node` 에 등록. **이 프로그램의 ROS 노드는 이것 1개뿐**

### 2. 카메라 모드면 로봇부터 연결 — [pick_test.py:471](../../ws/src/robot_control/robot_control/pick_test.py#L471)

```python
if param('source') == SOURCE_CAMERA:
    robot = make_robot(cfg, node, log)
    planned, rejected = plan_from_camera(...)       # 473 줄: 보기 + 계산
```

- **왜 계획 전에 연결?** 카메라 점을 BASE 좌표로 바꾸려면 *찍는 순간의 TCP 자세* 가 필요. 그래서 `dry_run:=true` 여도 로봇에 연결한다 (주석 468~469 줄)
- 결과: `planned` (집을 물건 계획) · `rejected` (거절 이유)

### 3. 로봇 준비: 서비스 대기 → set_tcp — [robot.py:173](../../ws/src/robot_control/robot_control/robot.py#L173)

| 줄 | 하는 일 | 두산 API |
|---|---|---|
| [179](../../ws/src/robot_control/robot_control/robot.py#L179) | 두산 서비스가 뜰 때까지 기다림 (bringup 이 안 켜져 있으면 여기서 멈춤) | — |
| [184](../../ws/src/robot_control/robot_control/robot.py#L184) | 지금 TCP 가 이미 `GripperDA_v1` 이면 건너뜀 (에뮬레이터는 같은 TCP 재설정에 −1) | `get_tcp` |
| [189](../../ws/src/robot_control/robot_control/robot.py#L189) | TP 에 등록된 TCP 사용 (Z 206 mm) | `set_tcp('GripperDA_v1')` |

- 이제부터 모든 posx 는 **플랜지가 아니라 TCP 점** 기준
- `_check` ([robot.py:314](../../ws/src/robot_control/robot_control/robot.py#L314)): 두산 반환값이 음수면 `MotionError` 로 바꿈. **두산 API 는 실패해도 예외를 안 내기 때문**

---

## ② 보기

### 4. 관찰 자세로: movej(home) → movejx — [scan_runner.py:39](../../ws/src/robot_control/robot_control/scan_runner.py#L39)

`plan_from_camera` → `scan_with_camera` → `move_to_observe`

| 줄 | 하는 일 | 두산 API |
|---|---|---|
| [36](../../ws/src/robot_control/robot_control/scan_runner.py#L36) | 관찰 자세 자체를 먼저 안전 검사 (`pose_problems`) | — |
| [39](../../ws/src/robot_control/robot_control/scan_runner.py#L39) | home 으로 | `movej(home 관절값)` |
| [40](../../ws/src/robot_control/robot_control/scan_runner.py#L40) | 관찰 자세로 | `movejx(observe_posx, ref=DR_BASE, sol=현재 해 공간)` |

- `observe_posx` = robot.yaml `camera_scan.observe_posx` **(568.2, −108.3, 287.6, 180, 180, 0)**: 카메라가 과자 3개 위 약 430 mm 에 오도록 실제 D435i 내부값으로 계산한 자세
- **movejx 인 이유:** 자세(posx) 로 가지만 관절 보간이라 먼 거리 · 손목 회전에 안전. 직선(`movel`)은 내려갈 때만 쓴다

### 5. 찍기: 5장 연속 같은 장면 기다리기 — [scan_runner.py:76](../../ws/src/robot_control/robot_control/scan_runner.py#L76)

최대 40장 (`max_frames`) 반복:

| 줄 | 하는 일 |
|---|---|
| [78](../../ws/src/robot_control/robot_control/scan_runner.py#L78) | 컬러 · 깊이 · camera_info 한 세트 (`wrist_camera`) |
| [79](../../ws/src/robot_control/robot_control/scan_runner.py#L79) | **그 순간 TCP** (`get_current_posx(ref=DR_BASE)`) |
| [80](../../ws/src/robot_control/robot_control/scan_runner.py#L80) ~ 81 | YOLO 분할 (`train_v6 best.pt`) → 마스크 목록 |
| [82](../../ws/src/robot_control/robot_control/scan_runner.py#L82) | 모든 물건이 화면 가장자리에서 10 px 안쪽인가 (`frame_ready`) |
| [84](../../ws/src/robot_control/robot_control/scan_runner.py#L84) | 같은 물건 목록이 연속이면 `stable` +1, 아니면 처음부터 |

- 5장 (`stable_frames`) 이 되면 그 장면을 쓴다. 40장 안에 안 되면 `VISION_FAILED` (로그 `cut at edge / none`)
- ⚠ **놓치기 쉬운 점:** 물건 *하나라도* 화면 끝에 걸리면 빼빼로가 잘 보여도 통과 못 함 (트러블슈팅 E2)

### 6. 빼빼로 재기: 마스크 → 포인트클라우드 → 사각형 — [camera_scan.py:131](../../ws/src/robot_control/robot_control/camera_scan.py#L131)

`scan_items` ([182 줄](../../ws/src/robot_control/robot_control/camera_scan.py#L182)) 가 물건마다 `measure_detection` 을 부른다.

| 순서 | 줄 | 하는 일 |
|---|---|---|
| 1 | [137](../../ws/src/robot_control/robot_control/camera_scan.py#L137) | 마스크를 조금 깎음 (가장자리 깊이는 튐) |
| 2 | [139](../../ws/src/robot_control/robot_control/camera_scan.py#L139) | 깊이 픽셀 → 카메라 좌표 → Hand-Eye `T_gripper2camera` × 찍은 순간 TCP → **BASE 좌표 점** (여기서 `z_correction_mm` 31 을 더함) |
| 3 | [140](../../ws/src/robot_control/robot_control/camera_scan.py#L140) | 작업대보다 6 mm 넘게 높은 점만 (작업대 점 제거) |
| 4 | [147](../../ws/src/robot_control/robot_control/camera_scan.py#L147) ~ 148 | 위에서 본 격자 → 가장 가까운 덩어리 → `cv2.minAreaRect` |
| 5 | [153](../../ws/src/robot_control/robot_control/camera_scan.py#L153) | 결과: 중심 (x, y) · yaw · 윤곽 크기 · 윗면 높이 (90 백분위) |

> **크기 · 높이는 robot.yaml 값을 쓰고, 카메라는 위치 · 방향만 쓴다.** 잰 크기 · 높이는 검사용 (다음 단계).

### 7. 검사하고 ItemSpec 만들기 — [camera_scan.py:218](../../ws/src/robot_control/robot_control/camera_scan.py#L218)

robot.yaml `items.pepero` **(160 × 85 × 25)** 와 비교:

| 줄 | 검사 | 걸리면 |
|---|---|---|
| [218](../../ws/src/robot_control/robot_control/camera_scan.py#L218) | 윤곽이 30 mm 넘게 다름 | 제외 (겹쳐 잡혔거나 오검출) |
| [224](../../ws/src/robot_control/robot_control/camera_scan.py#L224) | 높이가 20 mm 넘게 다름 | 제외 (세워졌거나 위에 다른 물건) |
| [188](../../ws/src/robot_control/robot_control/camera_scan.py#L188) ~ 197 | 물건 밖 점으로 작업대 높이 → 설정 34.5 와 5 mm 넘게 다름 | **안내만** (Hand-Eye 의심) |

통과하면 [231 줄](../../ws/src/robot_control/robot_control/camera_scan.py#L231):

```python
ItemSpec(name='pepero_1', size_mm=(160, 85, 25),     # 크기 · 높이: robot.yaml
         center_mm=카메라 중심, yaw_deg=카메라 yaw)     # 위치 · 방향: 카메라
```

---

## ③ 계산

### 8. 계획: 자세 6개 → 안전 검사 → 단계 목록 — [pick_test.py:117](../../ws/src/robot_control/robot_control/pick_test.py#L117)

`plan_from_camera` 가 `item:=pepero` 만 골라 `plan_picks` 를 부른다. 물건마다 세 줄이 핵심:

| 줄 | 함수 | 하는 일 |
|---|---|---|
| [117](../../ws/src/robot_control/robot_control/pick_test.py#L117) | `build_pick_place_task` | 자세 6개 계산 (다음 단계) |
| [119](../../ws/src/robot_control/robot_control/pick_test.py#L119) | `check_task` | 6개 자세의 **손끝** 높이 · 아래 보기 · 거리 검사. 걸리면 `rejected` → 로봇 안 움직임 |
| [120](../../ws/src/robot_control/robot_control/pick_test.py#L120) | `pick_place_steps` | 자세 6개 → 실행할 단계 목록 |

[113 줄](../../ws/src/robot_control/robot_control/pick_test.py#L113) `local_obstacle_top_mm`: 바로 옆 물건 윗면 → 접근점을 그보다 높게.

### 9. 잡는 높이 계산 (RG2 손끝 보정) — [grasp_geometry.py:190](../../ws/src/robot_control/robot_control/grasp_geometry.py#L190)

빼빼로 숫자로 따라가기:

| 줄 | 값 | 빼빼로 |
|---|---|---|
| [180](../../ws/src/robot_control/robot_control/grasp_geometry.py#L180) | 쥐는 폭 = 짧은 변 | **85 mm** |
| [192](../../ws/src/robot_control/robot_control/grasp_geometry.py#L192) | 집으러 갈 벌림 = min(쥐는 폭 + 30, 110) | min(115, 110) = **110 mm** |
| [194](../../ws/src/robot_control/robot_control/grasp_geometry.py#L194) | 손끝 보정 (`pick_compensation: open` → 벌린 폭 기준) | 110 벌림 기준 |
| [197](../../ws/src/robot_control/robot_control/grasp_geometry.py#L197) | `grasp_z` = 작업대 + (높이 − 파지 깊이) + 손끝 보정 | **TCP 가 갈 z** |

- RG2 는 벌릴수록 손끝이 올라간다 (0 → 110 에서 39.2 mm). 식: `h(w) = √(55² − ((w − 4.6)/2)²)`
- [201 ~ 206 줄](../../ws/src/robot_control/robot_control/grasp_geometry.py#L201): 6개 자세 모두 `tool_down_posx` (그리퍼가 아래를 봄, B = 180). pre_grasp · grasp · lift 는 x · y 가 같고 z 만 다름 → **수직으로 내려가 수직으로 올라옴**
- ⚠ **놓치기 쉬운 점:** 이 보정이 없으면 TCP 206 mm 기준으로만 계산해, 110 벌림에서 손끝이 약 30 mm 위에 멈춘다 (11-28 공중 쥐기 원인, 트러블슈팅 C3)

### 10. 단계 목록: 무엇을 어떤 순서로 — [motion_steps.py:111](../../ws/src/robot_control/robot_control/motion_steps.py#L111)

`pick_place_steps` ([209 줄](../../ws/src/robot_control/robot_control/motion_steps.py#L209)) = 집기 + 옮기기 + 놓기. 그중 **집기**:

| Step | 종류 | 빼빼로 | stage |
|---|---|---|---|
| 그리퍼 벌리기 | open | 110 mm | pre_grasp |
| ⓐ 집는 거점 | `movej` | `table_hub` 관절값 | pre_grasp |
| ① 물건 위 접근점 | `movejx` | pre_grasp 자세 | pre_grasp |
| ② 감속점 | `movel` (보통 속도) | 잡는 높이 위 | grasp |
| ③ 잡는 높이 | `movel` (천천히) | grasp 자세 | grasp |
| 잡기 · 폭 확인 | grip | 85 − 2 = **83 mm** ([128 줄](../../ws/src/robot_control/robot_control/motion_steps.py#L128)) | grasp |
| ④ 천천히 들기 → 접근점 | `movel` × 2 | lift 자세 | lift |

`stage` 는 계획(/pack) 에 보내는 진행 단계 이름.

---

## ④ 움직이기

### 11. 실행 시작 (dry_run:=false 일 때만) — [pick_test.py:490](../../ws/src/robot_control/robot_control/pick_test.py#L490)

- [482 줄](../../ws/src/robot_control/robot_control/pick_test.py#L482) `print_plan`: 계획을 화면에 찍음. `dry_run` 이 true 면 home 으로 돌아가 **여기서 끝**
- false 면 `run_on_robot`:

| 줄 | 하는 일 | 두산 API |
|---|---|---|
| [302](../../ws/src/robot_control/robot_control/pick_test.py#L302) | RG2 Modbus 신호 4개 등록 | `add_modbus_signal` |
| [303](../../ws/src/robot_control/robot_control/pick_test.py#L303) | home 으로 | `movej` |
| [308](../../ws/src/robot_control/robot_control/pick_test.py#L308) | 물건 1개 실행 (`run_one`) | — |

### 12. 움직이기 직전 마지막 검사: ikin — [pick_test.py:329](../../ws/src/robot_control/robot_control/pick_test.py#L329)

```python
robot.check_reachable(pick.task)      # 329: 자세 6개 모두 ikin → fkin 되돌려 비교
execute_steps(pick.steps, ...)        # 330: 단계 목록 실행
```

- `ikin` (posx → 관절) → `fkin` (관절 → posx) 이 원래와 다르면 팔이 못 가는 자세 → 실패
- 실패하면 [335 줄](../../ws/src/robot_control/robot_control/pick_test.py#L335) `recover_above`: 그리퍼 열고 물건 위로 `movel` 로 빠짐

### 13. 단계 종류 → 로봇 · 그리퍼 함수 — [executor.py:31](../../ws/src/robot_control/robot_control/executor.py#L31)

| 단계 종류 | 부르는 함수 | 두산 API |
|---|---|---|
| `movej` | `robot.move_joints_to` | `movej` |
| `movejx` | `robot.move_joint_to` | `movejx` |
| `movel` | `robot.move_line_to` | `movel` |
| open | `gripper.open` | `set_modbus_output` |
| grip | `grip_and_check` | `set_modbus_output` + `get_modbus_input` |

**왜 한 번 거치나:** 이 함수는 `robot` 이 진짜인지 가짜인지 모른다. 그래서 pytest 에서 `FakeRobot` 을 넣어 로봇 없이 같은 순서를 시험한다.

### 14. 내려가기: 두산 movel — [robot.py:237](../../ws/src/robot_control/robot_control/robot.py#L237)

②감속점 · ③잡는 높이 둘 다 여기로 온다.

```python
ret = dsr.movel(posx(target),
                vel=[vel_mm_s, ROTATION_VEL_DEG_S],      # [직선 mm/s, 회전 deg/s]. ③ 은 slow_vel_mm_s
                acc=[movel_acc, ROTATION_ACC_DEG_S2],
                ref=dsr.DR_BASE)                         # 항상 BASE 기준
self._check(ret, 'ABORTED', stage, 'movel')              # 241: 실패면 MotionError
```

- `ref=DR_BASE` 를 항상 붙이는 이유: 빼면 마지막 `set_ref_coord` 값을 써서 힘 제어 뒤 엉뚱한 좌표가 될 수 있음 ([두산 API 요약](협동2_두산API_요약.md) 9번)
- `_check` 가 `stage='③ 잡는 높이 (grasp)'` 를 붙여서, 실패 보고에 어느 단계인지 남는다
- 비교: [200 줄](../../ws/src/robot_control/robot_control/robot.py#L200) `movej` (거점), [230 줄](../../ws/src/robot_control/robot_control/robot.py#L230) `movejx` (접근점, `sol` 로 팔 자세 유지)

### 15. 쥐기: RG2 에 Modbus 로 명령 — [gripper.py:160](../../ws/src/robot_control/robot_control/gripper.py#L160)

`grip` ([144 줄](../../ws/src/robot_control/robot_control/gripper.py#L144)) → `_move`:

| 줄 | 두산 API | 값 |
|---|---|---|
| [161](../../ws/src/robot_control/robot_control/gripper.py#L161) | `set_modbus_output('rg2_force', …)` | 힘 × 10 |
| [162](../../ws/src/robot_control/robot_control/gripper.py#L162) | `set_modbus_output('rg2_width', …)` | 83 mm × 10 |
| [163](../../ws/src/robot_control/robot_control/gripper.py#L163) | `set_modbus_output('rg2_control', …)` | 이동 명령 |
| [164](../../ws/src/robot_control/robot_control/gripper.py#L164) | — | 손가락이 움직일 시간 대기 |

그다음 [147 줄](../../ws/src/robot_control/robot_control/gripper.py#L147) `read_width_mm` (`get_modbus_input`) 으로 실제 폭을 읽고, [executor.py:48](../../ws/src/robot_control/robot_control/executor.py#L48) `grip_and_check` 에서 85 ± 8 인지 본다.

⚠ **지금 알려진 문제:** 폭이 항상 0.0 으로 읽혀서 `grip_check_mode: warn` (경고만 하고 계속). 그래서 빈손이어도 코드는 모른다 (트러블슈팅 C1).

---

## 16. 여기까지 오면

손가락이 빼빼로를 쥔 상태. 이어서 ④ 들기 (`movel`) → 놓기 ([motion_steps.py:162](../../ws/src/robot_control/robot_control/motion_steps.py#L162) `place_steps`) → home.

### 문제가 나면 어디부터 볼까

| 증상 | 먼저 볼 단계 |
|---|---|
| 시작하자마자 멈춤 | 3 (서비스 대기 · `set_tcp`) |
| `cut at edge / none`, `VISION_FAILED` | 5 (화면 안 · 5장 연속) |
| 크기 · 높이 차이로 제외 | 6 · 7 (카메라 높이 `z_correction_mm`, Hand-Eye) |
| 위치가 옆으로 어긋남 | 6 (Hand-Eye x · y) |
| 공중에서 쥠 / 너무 깊이 내려감 | 9 (손끝 보정 · 높이) |
| `UNSAFE_POSE`, `OUT_OF_REACH` | 8 · 12 (안전 검사 · `ikin`) |
| 쥐었는데 빈손 | 15 (폭 읽기 0.0 문제) |
