# 누운 물건 집기 (robot_control 추가분, 2026-12-03)

제어 파트 `ws/src/robot_control` 파일을 덮어쓰지 않으려고, 계획 파트가 추가한 줄만 **패치**로 둔다.
`make_run_folder.sh` 가 실행 폴더를 만들 때 develop_RL 의 robot_control 위에 이 줄만 얹는다.

| 패치 | 대상 | 내용 |
|---|---|---|
| `patches/camera_scan.patch` | `robot_control/robot_control/camera_scan.py` | `is_lying` · `lying_pose` · `matrix_to_quat`: 세운 자세로 크기가 안 맞고 세 변을 정렬하면 맞으면 누운 물건 → 3D 쿼터니언 + 지금 자세 크기로 통과, 그리퍼에 안 들어가면 '누움' 으로 제외 (`ScanResult.lying`) |
| `patches/task.patch` | `robot_control/robot_control/task.py` | `ItemSpec.pose_quat` (누운 물건의 3D 자세, 기본 None) |
| `patches/pack_plan.patch` | `robot_control/robot_control/pack_plan.py` (오버레이 판) | 쥐는 변을 지금 놓인 자세 기준으로 읽기 (length = 긴 수평 변, width = 짧은 수평 변), `alt_pick` 도 같음 |
| `patches/test_camera_scan.patch` | `robot_control/test/test_camera_scan.py` | `is_lying` · `lying_pose` 시험 |

손으로 얹으려면 (ws/src 에서):
```bash
patch -p1 -d ws/src < patches/camera_scan.patch
```
제어 파트에 넣을지는 제어 파트가 정한다 (확인 요청). 인지 파트 `perception` (scene · perception_node) 은 `pose_quat` 이 없으면 예전대로 동작한다.

## 실제 로봇 시연에서 정한 추가분 (2026-12-04 · 제어 파트 확인 요청)

2026-12-03 실물 시험(18:32 · 18:54 로그)으로 정한 것. **동작 코드는 기본 모듈**(MuJoCo · 실물 공통)에, **실물 설정값만** 실물 키트에 둔다.
코드는 설정을 켜야 동작하므로 MuJoCo(`robot_sim.yaml`)와 develop_RL 의 원래 `robot.yaml` 로는 예전과 같이 돈다.

| 어디 | 파일 | 내용 |
|---|---|---|
| `patches/camera_scan_real.patch` (공통) | `robot_control/robot_control/camera_scan.py` | `ignore_zones` · `in_zone`: 손목 카메라 아래 가운데에 늘 보이는 노란 RG2 손가락(`chocoss 0.71` 오검출) 영역의 검출 무시 (`camera_scan.ignore_zones` 가 있을 때만). `refit_kind`: 크기가 안 맞으면 크기(세움 · 누움)가 가장 잘 맞는 다른 상품으로 다시 판정 (`camera_scan.refit_by_size: true` 일 때만) |
| `patches/yolo_device_scan_runner.patch` (공통) | `robot_control/robot_control/scan_runner.py` | `yolo_kwargs`: YOLO 장치(`YOLO_DEVICE` · CPU 스레드 `YOLO_THREADS` · GPU 면 16비트), 다른 상품 상자가 겹치면 하나만 (`agnostic_nms`), 스캔에 `ignore_zones` 전달 |
| 오버레이 `ws/src/robot_control/robot_control/pack_plan.py` · `tip_motion.py` (공통) | 같은 파일 | `tipping.mode: push` (`table_push_pick`): 상자 안 눕히기(E)가 안 되면 멈춤턱 없이 작업대 제자리에서 집지 않고 윗부분을 밀어 넘어뜨리고 이 물건은 끝냄 → 계획이 CV 적재 확인에서 '작업대에 남음'을 보고 다시 인식해 누운 물건 집기로 넣음 (`mode: push` 일 때만) |
| 오버레이 `ws/src/perception/perception/detector.py` (공통, 인지) | 같은 파일 | 인지 노드 YOLO 호출에 위 장치 설정 · 무시 영역 |
| `real_patches/robot_real_extra.patch` (**실물만**, `make_yolo_real.sh`) | `robot_control/config/robot.yaml` | 상품 8종 (Phase 2 다이제 · 초코송이 · 초코비 · 초코픽, 크기 = DB) · `product_aliases` P004 = Diget (페이즈 1 P004: pie 는 주석) · P005~P007 · 손가락 깊이 30 → 60 · 원통/육각/사다리꼴 조임 5/5/4 · `carry_over` true · `grasp_retry_other_side` true · `tipping` true `mode: push` · `ignore_zones` [[0.55, 0.88, 0.82, 1.0]] · `refit_by_size` false. **안 바꾼 것**: `home_after_cancel` false · `box_frame` config · `z_correction_mm` 31 |

시험: MuJoCo 실행 폴더(공통 코드 + `robot_sim.yaml`/원래 `robot.yaml`) robot_control · perception 193 통과, 2 실패는 원래부터 실패하던 `test_goal_to_tasks_follows_plan_axes`(쥐는 폭 경고) · `test_control_adapter_accepts_scene_object`(import). 실물 실행 폴더는 시연 ZIP(`yolo_real_1203(시연).zip`)과 코드가 같다.
