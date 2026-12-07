# packing_looping 실물 시험 반영 (놓기 · 밀기 막힘, 카메라 끊김, 보이는 물건 주문, 든 채 남은 물건)

- 파트: 통합
- 작업자: HOTEASIK
- 일시: 2026-12-04 09:47 ~ 14:26 (파일 수정 시각 기준. 작업 대화가 남아 있지 않아 커밋 안 된 `git diff` 로 뒤에 정리함)
- 사용 AI: 확인 안 함 (작업 세션 기록 없음. 이 기록은 Claude Opus 5.5 가 diff 를 읽고 씀)

## 목표
12-03 ~ 12-04 실물 시험에서 나온 멈춤 · 오판을 고친다. (각 항목은 코드 주석에 적힌 실물 증상 기준)

## 한 일
- **놓기 · 밀기 막힘 감지** (`motion/skills.py`): 구간 목표까지 남은 거리가 `stall_s` 3 s 동안 `stall_mm` 1 mm 도 안 줄면 막힘.
  - 놓기 하강: 남은 거리 ≤ `commit_close_mm`(4) 이면 그 자리에서 놓음, 아니면 위로 빼고 `PLACE_STALL` → 든 채 사람 확인 (`conductor.py`).
  - 밀기 하강 막힘 → 빼기, 밀기 중 막힘 → 더 밀지 않고 빼기. 게이트가 멈춘 동안은 막힘으로 안 셈.
- **밀기 최소 높이** (`planning/plan.py` `push_min_h_mm`): 미는 손가락 자리 아래에 먼저 놓인 물건 · 상자 벽이 있으면 그 윗면 + 5 mm 아래로 안 내려감. 그 높이로 물건 옆면을 3 mm 도 못 밀면 밀기를 빼고 띄운 채 둠 (계획 trace 에 남김). (12-03 실물: 벽 쪽 마이쮸를 밀다 손가락이 얹혀 1 분 넘게 누름)
- **놓을 때 벌림 폭**: 계획은 손가락 닫히는 축 양옆 좁은 틈에 맞춰 벌림을 줄임 (`GripperSpec.release_open_mm(side_gap_mm)`, 한쪽 최소 `release_min_mm` 3). 실행기는 집을 때 읽은 폭 + 계획 여유(최소 6, 최대 110) 로 엶 (`_release_width`). (12-04 실물: 계획 50 · 읽은 59 → 56 으로 '열기' 가 오히려 닫음)
- **든 채 이동 높이**: 들고 있으면 물건 바닥이 가장 높은 상자 벽 + `carry_margin_mm`(40) 이상 (`SkillConfig.carry_floor_h`, node 가 `robot.yaml` `wall_top_z_mm` 로 정함). (12-03 실물: 초코비가 상자 벽에 걸림)
- **계획 손가락 여유 · 벽 여유**: node 가 `robot.yaml` `gripper` 값을 계획에 넣음 (`GripperSpec.from_config`). 손가락 여유로 안 들어가면 여유 0 (붙여 놓고 밀기) 로 다시 계획. 새 설정 `plan_wall_margin_mm: 5.0` — 상자 안쪽을 사방 5 mm 줄여 계획.
- **카메라 못 보는 구간**: 집기 · 놓기 하강 ~ 위로 빼기(`DESCEND · COMMIT · CLOSE · LIFT · OPEN · RETREAT`) 동안 감시 · 동작 쪽 관측 나이 검사를 뺌 (`SkillMotion.camera_blind`, `monitor.py`, `workers.py`). (12-04 실물: 놓기 하강 3 mm 앞 깊이 부족 → '관측 공백' 멈춤 → 재관측이 끝없이 기다림)
- **카메라 감시** (`ros/node.py` `_camera_watch`, 0.5 s): 원본 영상 안 옴 / 원본은 오는데 짝 안 맞음(짝 버퍼 비움) / 검출 3 s 넘게 안 끝남 을 가려 한 번 경고 + 화면 알림 `CAMERA_STALL`. `[관측진단]` 줄에 원본 · 짝 수 추가.
  - `FramePairer` (`ros/observe.py`): 짝 실패 시각 차가 15번 한 값 근처로 몰리면 그 차(offset)를 빼고 짝지음, `reset()` 추가.
  - 상자 찾기: 새 깊이 프레임 0장 시점이 2번 이어지면 나머지 시점을 돌지 않고 '카메라 새 영상 없음' 으로 알림.
- **보임 판정 렌더** (`world/render_gpu.py` `frame_render`): GPU 가 없으면 numpy 렌더를 1/4 해상도로 그려 늘림. (12-04 실물: 물건 하나 40~130 ms → 3개에서 '관측 공백' 반복)
- **보이는 물건 주문**
  - 처음 셀 때 가장자리에 걸린 물건이 있으면 그쪽을 보고 다시 세서 합침 (`scene_edge_looks` 2, `counted_tracks` · `split_counts`). 그동안 새 주문 거절, 정지 · 취소면 세기 중단.
  - 계획이 물건을 못 찾을 때 가장자리 검출이 없으면 **마지막으로 본 자리**를 보러 감 (`TrackerPerception.last_seen_candidates`). (12-04 실물: 젤리를 한 번 보고 더했는데 놓쳐 바로 사람)
  - 다시 봐도 작업대에 없는 물건은 주문에서 빼고 재계획 (`ConductorConfig.drop_missing` 기본 켬, 나중에 더한 것부터, 뺀 수만큼 다시 더하지 않음). (12-04 실물: 마이쮸 1개가 트랙 2개 → 2개로 셈)
  - 다 놓은 뒤 끝내기 전 관찰 자세에서 작업대를 한 번 더 봄 → 남은 물건이면 주문에 더함 (`look_home`). (12-03 실물: 마이쮸 남기고 완료)
- **상자 확인 '있음' 버튼**: 상자 안이 계획과 다르다고 멈췄을 때, 사람이 보고 계획대로면 '있음' → 다음 물건 (`/api/box_ok`, `/looping/resume` `box_ok`).
- **그리퍼 열기 (개발자 탭)**: 수동 명령 `open` — 들고 있어도 됨, 그리퍼를 열고 든 기록 지움. 새 주문 때 지난 주문에서 든 물건이 남아 있으면 주문 거절 + 안내 (그리퍼 잡힘 신호가 없으면 기록만 지움). (12-04 실물: 든 채 취소 → 다음 주문이 '물체를 든 중' 으로 상자를 못 봄)
- 문서: `docs/실행/packing_looping_실행방법.md` 명령 표 정리, `docs/README.md` 발표 자료 줄.

## 결정한 것
- 확정 (코드 주석 `[사용자 12-04: 5]`): `plan_wall_margin_mm` = 5.
- 그 밖의 값(`stall_s` 3 · `stall_mm` 1 · `PUSH_CLEAR_MM` 5 · `PUSH_CONTACT_MM` 3 · `release_min_mm` 3 · `carry_margin_mm` 40 · `scene_edge_looks` 2)은 `[튜닝]` 표시 — 누가 정했는지 확인 안 함.

## 산출물
- 수정: `ws/src/packing_looping/` — `config/robot.yaml`, `adapters.py` · `conductor.py` · `monitor.py` · `system.py` · `workers.py` · `scene_order.py`,
  `motion/skills.py`, `planning/bin_packing.py` · `plan.py`, `ros/manual.py` · `node.py` · `observe.py`, `ui/server.py` · `view.py` · `web/app.js` · `dev.js` · `index.html`, `world/render_gpu.py`
- 새 시험: `test/test_camera_stall.py` · `test_drop_missing.py` · `test_edge_lastseen.py` · `test_finger_clearance.py`. 수정 시험: `test_box_flow.py` · `test_manual.py` · `test_realtime.py` · `test_skills.py`
- 25 파일 +819 / −86 줄, **커밋 안 함**
- 시험 (2026-12-04 일일정리 때 실행): `pytest` 617 통과 · 4 실패 · 3 건너뜀. 실패 4개(`test_flow::test_persistent_uncertainty_waits_for_human`, `test_parts::test_grasp_failed_policy_code_rule_then_safe_default` · `test_drop_without_gripper_signal_is_caught_by_vision`, `test_relocate::test_relocate_skips_avoid_old_and_held_tracks`)는 **마지막 커밋(d5c7b0a) 코드에서도 똑같이 실패** → 오늘 바꾼 것 때문 아님.

## 참고 자료
- 없음 (저장소 안 코드만)

## 다른 파트 영향
- 화면: 사람 확인 화면에 '있음' 버튼, 개발자 탭에 '그리퍼 열기' 버튼.
- 인지: 보임 판정 렌더가 GPU 없으면 1/4 해상도 (판정 정밀도 변화 확인 안 함).

## 미해결 · 질문
- 빌드 · 실물 실행으로 고친 것을 확인했는지 **확인 안 함** (`ws/log` 에 오늘 빌드 기록 9개는 있음).
- 위 시험 4개 실패는 예전부터 있던 것 — 원인 확인 안 함.

## 다음 할 일
- 실물에서 놓기 막힘 · 밀기 최소 높이 · 벌림 폭 · 카메라 감시 · 보이는 물건 주문(가장자리 · 마지막 본 자리 · 없는 물건 빼기 · 끝내기 전 다시 보기) 확인
- 예전부터 실패하는 시험 4개 정리
- 커밋 (사람이 직접)
