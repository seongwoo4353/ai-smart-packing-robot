# packing_looping 상자 찾기 실물 튜닝 (훑기 · J6 · 높이 보정 · 물건 칸 건너뛰기 · 비뚤어진 상자)

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-12-03 18:00 (16:40 ~ 18:00 실물 시험과 함께)
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
오전에 만든 상자 찾기(`box_locate`, 실물 시험 안 했음)를 실물로 돌리며 "상자 못 찾음 → 주문 보류"가 나는 원인을 찾아 고친다.
같은 시간에 YOLO 모델 기본값 변경, LLM 복구 로그 보강도 함.

## 한 일 (실물 로그 · 원자료로 원인 확인 → 재현 시험 → 고침, 시험은 모두 먼저 실패 확인)
1. **YOLO 기본 모델**: `robot.yaml camera_scan.model_path` → `history/history_인지/camera_test/best.pt` (클래스 8개, RF-DETR 와 이름 같음).
2. **상자 찾기 시점 대부분이 작업 공간 밖** (16:56 로그: 대각선 꼭짓점 4개 중 3개가 y 330 넘음 · 반경 650 천장 220):
   - 관찰 높이(TCP z 287.6) 그대로 **상자 둘레를 훑기** (`sweep_points`: 꼭짓점 · 긴 변 가운데, 최대 150 mm 간격, B002 = 6곳).
   - 시점마다 **J6 를 0 · +90 · 180 · −90° 로 돌려** 작업 공간 여유(±20 mm) 안이면 그대로 감 (B002 6곳 모두 당김 0).
     다 안 되면 당김이 가장 적은 각도로 **같은 높이로 로봇 쪽으로 당김**(`slide_inward`, 최대 100 mm).
   - 당긴 자리가 한계 바로 안(y 329)이라 다음 시점 경로가 넘던 것 → 여유 20 mm.
3. **복구 경로가 사람 메시지(이유)를 버려 로그에 상자 판정 이유가 없음** → `BOX_PROBLEM → 복구 판단: <이유>`.
4. **벽이 하나도 안 잡힘 (17:18)**: 카메라 깊이가 31 mm 낮게 재짐 (11-28 실측) — 물건 인식은 `vision.z_correction_mm: 31` 을 더하는데
   상자 찾기는 안 더함 → 벽 윗면 186 이 155 로 → 기준 171 아래. `DepthFrame.z_add_mm` 로 같은 보정.
5. **두 변 잡았는데 '직각 아님 (−177.8°)' (17:24)**: 직선 방향 부호(SVD)에 따라 ±180° 가 남던 접기 버그 → `_line_angle`.
6. **원인 찾기용 원자료 저장**: `box_locate.dump_dir` (찾기마다 npz: 깊이 원본 · 카메라 자세 · 내부값 · 점 · 결과). 못 찾으면 점 요약 한 줄 로그.
7. **넣은 뒤 y 벽 0 (17:43)**: 원자료 분석 — 벽 점은 충분. 오레오(222 × 52)를 넣으면 바닥 사각형(+20)이 상자 폭 260 을 다 덮어
   **y 벽 훑기 선 48 개가 '물건 지남'으로 통째로 버려짐**. → 선 위 물건 구간만 건너뛰고 계속 훑음.
   덤: 모든 프레임 화면 아래 깊이 150 ~ 200 mm = **그리퍼 손가락** → `min_depth_mm: 250` (손가락 점이 z 300 ~ 318 로 들어옴).
8. **'두 변이 직각이 아님 (3.0°)' (17:51)**: B002 가 실제로 비뚤어짐 — 원자료 5개 모두 짧은 벽이 긴 벽보다 2 ~ 3° 더 돎,
   11-28 손끝 실측 A→D 도 3.0°. → `perp_tol_deg` 3 → 6, **상자 각도 = 긴 벽 각도** (반반 섞으면 짧은 벽 비뚤어짐 절반이 들어감).
- 시험: 전체 `pytest -q test` → **583 passed, 4 failed** (4개는 작업 전부터 실패: test_flow 1 · test_parts 2 · test_relocate 1).
  오늘 실물 원자료 5개 → 지금 판정으로 모두 '상자 찾음 (4변)'.

## 결정한 것
- (사용자) 상자 확인 위치 높이 그대로 상자 위를 훑기 · J6 돌려서 확인 · 원인부터 찾기(원자료 저장) · 고침 1 + 3 (물건 칸 건너뛰기 · 손가락 빼기) ·
  1 ~ 2 (직각 허용 6° · 긴 벽 각도).
- (사용자) 2번 방식 "한 면을 찾으면 따라 이동"은 보류 (장단점 정리만, 오늘 실패는 시점 문제가 아니었음).
- (내 판단) 훑기 · J6 · 당기기는 설정으로 (`sweep` 코드 기본 끔, robot.yaml 켬). 긴 벽 각도: '길이 비례로 섞기'를 제안했으나
  계산해 보니 비뚤어짐이 그대로 남아(+1.3° vs 긴 벽 +0.2°) 긴 벽만 쓰도록 바꿈.

## 산출물
- 수정: `ws/src/packing_looping/packing_looping/box_locate/locator.py` (`sweep_points` · `cloud_summary` · `_line_angle` · `_skips` · 설정
  `sweep` · `sweep_step_mm` · `max_slide_mm` · `sweep_wrist_deg` · `dump_dir` · `min_depth_mm` · `perp_tol_deg` 6) · `box_locate/depth.py` (`z_add_mm` ·
  `min_depth_mm`) · `box_locate/log.py` (`dump_locate`) · `workers.py` · `adapters.py` (`look_over`) · `motion/observe_move.py`
  (`slide_inward` · `inside_with_margin`) · `ros/node.py` (`view_pose_wrist`) · `ros/observe.py` · `ros/real.py` · `conductor.py` (복구 이유 로그) ·
  `config/robot.yaml` (`model_path` · `box_locate` 새 키)
- 새 시험: `ws/src/packing_looping/test/test_box_sweep.py` · `test_box_dump.py` · `test_box_locate_real.py`, 시험 추가 `test_box_depth.py` ·
  `test_box_locator.py` · `test_recover_fixes.py`
- 시험 자료 (실물 원자료를 1 mm 칸 최대 높이로 줄임, 각 1 MB): `ws/src/packing_looping/test/data/box_locate_real_20261203_{start,place,place2}.npz`

## 참고 자료
- 실물 로그 `~/.ros/log/python_*.log` (16:56 · 17:06 · 17:18 · 17:24 · 17:29 · 17:41 · 17:49 실행), 원자료 `~/.ros/packing_looping/box_locate/*.npz` (git 밖)
- `history/history_통합/2026-12-03_0900_packing_looping-상자찾기-따라가기.md` (오전 설계)

## 다른 파트 영향
- 제어: 상자 확인 때 팔이 상자 위 6곳을 돌고 J6 가 ±90 · 180° 돌 수 있음 (케이블 확인). 시점마다 약 3 s → 상자 확인 시간 늘어남.
- 인지: 상자 찾기도 `vision.z_correction_mm` 를 씀 (Hand-Eye 다시 보정해 0 이 되면 같이 바뀜). 카메라 250 mm 안 깊이는 상자 찾기에서 버림.

## 미해결 · 질문
- **상자 안 낯선 물건을 못 거름** (17:29 다이제를 미리 넣어 둠): 빈 상자 확인은 크기 · 자리만, 넣은 뒤 확인은 기록한 물건만 비교, 계획은 빈 상자로 봄 → 다음 작업.
- 17:50:54 원자료: 긴 벽 둘이 9° 다르고 안쪽 폭 161 (실제 170) — y0 벽을 잘못 잡았는데 크기 허용 ±10 안이라 통과 · 따라감. 마주 보는 벽 평행 검사 필요할 수 있음.
- 오레오 넣는 동안 상자가 약 30 mm · 7° 밀린 것으로 잼 (17:49 → 17:51) — 자로 확인 안 함.
- 상자가 3° 비뚤면 짧은 벽 쪽 끝이 약 9 mm 안으로 들어옴 — 계획 여유로 덮이는지 확인 안 함.
- 물건을 든 채 상자 찾기: 카메라 ~ 벽 윗면 약 295 mm (계산) 라 `min_depth_mm` 250 여유가 작음 — 실측 안 함.
- LLM: 키는 찾지만 OpenAI 가 `PermissionDeniedError` (키 · 프로젝트 모델 권한 확인 필요).
- 빌드 · 마지막 수정(직각 6° · 긴 벽 각도 · 물건 칸 건너뛰기 · 손가락) 실물 확인 안 함.

## 다음 할 일
- 빌드: `cd ~/Desktop/claude/cobot2/ws && colcon build --packages-select packing_looping && source install/setup.bash`
- 실물: 빈 B002 → 오레오 · 다이제 넣기 → 상자 찾기 두 번 모두 '찾음'인지, `상자 찾기 점검` 줄 · 원자료 확인
- 상자 안 물건이 있을 때 (빈 상자 확인 · 낯선 물건 · 계획) 설계
- 원인 확인 끝나면 `robot.yaml box_locate.dump_dir` 비우기 (한 번 약 6 MB)
