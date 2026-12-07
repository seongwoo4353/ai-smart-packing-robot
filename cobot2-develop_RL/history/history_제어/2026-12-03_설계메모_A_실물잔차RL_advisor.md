# 설계 메모: (A) 실물에서 잔차 RL 모델을 판마다 1번 실행 (`pick_test -p residual:=on`)

- 파트: 제어 · 작성: 2026-12-03 (노트북 Claude Code) · 상태: **설계만, 코드 없음**
- 목표: 시뮬 잔차 RL 2차 모델 `cobot2_mac_results_2026-12-03/cobot2_rl_runs/2026-12-03_0023_residual7/best/best_model.zip`
  (시뮬 283/300 = 94 %) 을 실물 집기 직전에 "조언자" 로 1번 불러 보정값 4개 (깊이 · 옆 · 기울기 · 힘) 를 받는다.
  학습은 하지 않음 (추론만). 옵션 기본 off → Phase 1 동작 그대로.

## 1. 모델이 보는 관찰 (37칸) — 판 시작 1번 [확인됨, 맥 `코드_변경` 의 `approach_grasp_env.reset` · `_go_to_start` · `_snapshot`]
시뮬 reset 순서: 관찰 자세에서 잼 → 자세 판단 (`grasp_plan.estimate_pose`, 잰 높이) → **시작 자세** 로 이동
(잰 중심 위, 손끝 = 잡는 높이 + `above_grasp_levels_m[level]`, 평가 · 규칙은 마지막 단계 = **+100 mm**) →
yaw = `grasp_frame.grasp_yaw(...)` → 힘 센서 영점 → **시작 자세에서 다시 잼** → 그 상태로 관찰 37칸.

| 칸 | 시뮬 값 | 실물에서 만드는 법 |
|---|---|---|
| 물건 one-hot 7 · 자세 one-hot 3 | `product_id` · `seen_pose_index` (잰 높이로 판단) | `resolve_kind` 의 DB ID (P001 …) · 실물은 지금 자세 1개 → `estimate_pose` 재사용 |
| 크기 3 · 질량 · 힘 상한 | 시뮬 `GraspItem` · `ITEM_LIMITS` (`approach_config.py`) | **시뮬 값 그대로** 가져와야 함 (실물 yaml 값 아님 — 모델이 본 분포) |
| 잰 값 9 | `Measurement` (실물 `camera_scan` 과 같은 타입) 를 TCP 기준 상대값으로 | 실물 `measure_detection` 결과 + **가상 시작 TCP** (아래) |
| TCP 높이 · 기울기 · 그리퍼 폭 · 잡힘 | 시작 자세 z · 0 · 벌린 폭 · 0 | 계산값 (팔을 실제로 시작 자세까지 안 움직여도 됨, 관찰은 숫자만 봄) |
| 손목 힘 3 | 영점 뒤 + 잡음 (오프셋 ±2 N · 잡음 1 N) | `[0, 0, 0]` (영점 직후, 시뮬 분포 안) 또는 `get_tool_force` − 영점 |
| 설정 힘 · step 비율 | `MIN_FORCE_N` · 0 | 같은 상수 · 0 |
| 여분 4 | 0 | 0 |

**중요**: 실물 `vision_refine` 촬영 자세 (카메라 작업대 위 330 mm) 는 시뮬 시작 자세 (잡는 높이 + 100 mm) 와 다름 →
TCP 칸에 촬영 자세를 넣으면 dz 가 분포 밖. **TCP 칸은 "시작 자세였다면" 의 계산값** 을 넣는다.
잰 값은 시뮬도 시작 자세 (가까이) 에서 다시 잰 것 → 실물은 `vision:=on` 의 가까운 측정을 쓰는 것이 가장 가까움 [추정].

## 2. 구조 (제안) — 관찰을 다시 짜지 않고 시뮬 함수를 그대로 씀
- 새 파일 **`ws/src/cobot2_sim/cobot2_sim/real_advisor.py`**
  - 입력: DB ID · 실물 `Measurement` · 모델 경로 / 출력: `RuleOffsets` (`gym_residual.offsets_from_action`)
  - `StepState` 를 직접 채워 `approach_observation.observation()` 호출 → 시뮬과 **같은 함수로** 37칸 (순서 · 단위 어긋날 일 없음)
  - `stable_baselines3.PPO.load(...).predict(obs, deterministic=True)`
  - 이유: `cobot2_sim` 은 이미 `robot_control` 을 import 함 (반대 방향 새 의존 없음). 관찰을 실물 쪽에 두 번 짜면 어긋남 위험
- `robot_control/pick_test.py` (+10 ~ 20줄): `residual` 파라미터 (기본 off). on 일 때만 **함수 안에서** `from cobot2_sim.real_advisor import advise` (지연 import → off 면 SB3 · torch 없어도 실행됨)
- 보정 적용 — **`grasp_geometry.py` 안 고침** (시뮬 · `pack_server` 영향 0):
  - 깊이 → 그 판만 `dataclasses.replace(cfg, grasp_raise_by_product={..., pid: 원래값 − depth_mm})` ("더 깊게" = 올림 음수)
  - 옆 → `ItemSpec.grip_offset_mm` 의 닫는 방향 성분 (짧은 변 쥘 때 dy) `replace`
  - 힘 → `ItemSpec.grip_force_n × (1 + force_shift)` 비율 (시뮬 `force_ratio` 정의 확인 필요)
  - 기울기 → 버림 (실물 기울여 잡기 없음, 값도 ±4.5°)
- 안전 자르기 (yaml `residual:` 새 칸): 깊이는 손끝 ≥ 작업대 + `z_above_table_min_mm` 3 이 되게, 옆 ±5, 힘은 물건 `grip_force_n` ± 30 % 와 RG2 범위 안. 자른 값 · 원래 값 둘 다 로그

## 3. 시뮬 ↔ 실물 기준 차이 (보정값 뜻이 바뀌는 곳)
- 깊이 기준: 시뮬 min(20, 0.6 h) · 실물 min(30, 0.6 h) → h > 33 mm 물건 (오레오 50) 은 기준이 다름. 첫 시험은 **h ≤ 33 물건만** (빼빼로 25 · 마이쮸 10) 또는 오레오는 깊이 보정 0
- 마이쮸: 평균 +6.4 mm 가 나오면 손끝이 작업대 아래 → 자르기 필수
- 실물 물건 3종 · 눕힌 자세만 (`camera_scan.py:224` 높이 1개 비교). 새 4종 · 세운 자세는 실물이 거절

## 4. 할 일 순서
1. (사람) 맥 `코드_변경/` 을 노트북 `ws/src/cobot2_sim` 에 덮어쓸지 결정 → 덮어쓰기 + `python -m pytest -q ws/src/cobot2_sim/tests` (맥 59 passed). **모델이 v1.6 코드로 학습됐으므로 필수**
   - **완료 12-03**: 백업 `~/cobot2_sim_backup_2026-12-03` (110개 동일 확인) → 14개 덮어씀 → `~/cobot2_sim_venv/bin/python -m pytest -q cobot2_sim/tests` (PYTHONPATH=cobot2_sim:robot_control) **59 passed**
2. 실행 환경: `~/cobot2_sim_venv` 에 mujoco 3.9.0 · stable_baselines3 2.9.2 있음 [확인됨]. 실물 `pick_test` 는 YOLO 때문에 `~/.venvs/yolo` 로 실행 → 거기엔 둘 다 없음. 어느 venv 에서 advisor 를 부를지 정해야 함 (yolo venv 에 설치 또는 advisor 만 따로 실행)
   - **완료 12-03**: yolo venv 에 설치 (dry-run 으로 기존 패키지 변경 없음 확인 → `pip freeze > ~/yolo_venv_freeze_2026-12-03.txt` → stable_baselines3 2.9.2 · gymnasium 1.4.0 · mujoco 3.9.0). 확인: numpy 1.26.4 · torch 2.15.0+cpu 그대로, import 모두 성공 (사용자 실행)
3. (AI · 맥 가능) `real_advisor.py` + 테스트: **시뮬 한 판의 reset 관찰 == 같은 판 Measurement 로 advisor 가 만든 관찰** (일치 시험이 핵심)
4. (AI) `pick_test.py` 연결 · yaml `residual:` 칸
5. (사람) `colcon build --packages-select robot_control cobot2_sim` → `dry_run` 로 보정 전 · 후 grasp Z 비교
6. (사람) 실물: 같은 배치에서 `residual:=off` / `on` 번갈아 각 10판, `run_log`

## 확인 안 함
- `force_shift` 를 실제 힘으로 바꾸는 시뮬 식 (`approach_rule.base_force_ratio` · `RuleController`)
- 옆 보정 부호 (시뮬 닫는 방향 + 와 실물 `grip_offset_mm` 축의 대응)
- `environment.py` 가 import 시 MuJoCo 모델을 여는지 (실물 venv 에 mujoco 필요 여부)
