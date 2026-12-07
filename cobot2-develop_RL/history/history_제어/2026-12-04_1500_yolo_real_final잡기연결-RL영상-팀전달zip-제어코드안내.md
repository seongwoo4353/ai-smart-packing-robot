# yolo_real_final 에 PPO OFF 잡기 연결 (진행 중) · 잔차 RL 영상 · 팀 전달 zip 2개 · 제어 코드 안내

- 파트: 제어
- 작업자: ysm0066
- 일시: 2026-12-04 15:00 경 ~ 18:00 경 (이후 RL 회고 논의, 12-05 0시 넘어 끝)
- 사용 AI: Claude Opus 5.5 (Claude Code)

## 목표
- 통합에 쓸 잡기 방식을 정한다 (PPO OFF / ON).
- 팀원 통합 폴더 사본 `yolo_real_final/` 의 `/pack` 경로에 제어 담당의 PPO OFF 잡기(자세별 파지)를 붙인다.
- 강화학습 · 제어 코드를 팀원(결과 보고서 담당)에게 보낼 묶음으로 정리한다.

## 한 일

### 1. 통합에 쓸 잡기 방식 (15:00 경)
- 실물 결과(오늘 오전 · 오후): 자세 단위 OFF 15/16, ON 14/16. ON 경로에는 무게중심 이중 적용 버그가 있었고 고친 뒤 빌드 · 실물 확인 안 함.
- 결정(확정, 사용자): 통합에는 **PPO OFF** 를 쓴다. 발표에서는 "실물에서는 OFF 가 더 나았다"로 말한다 (AI 의견: 16 회 중 1 회 차이라 통계적 의미는 없음, 수치를 같이 제시).

### 2. `yolo_real_final/` 조사 (팀원 통합 폴더 사본, `~/Downloads/yolo_real_final` 과 같은 내용)
- 이 폴더의 PPO 는 **계획(적재 자리) PPO** (`models/ppo_v6_sim.pt`) 이고 제어 잔차 RL 과 다름. 계획 PPO 끄기 = `ALGO=exact`.
- 들어 있는 `robot_control` 은 팀원이 따로 고친 사본: 제어 담당 12-04 보정(깊이 50 · +1 N · 손끝 여유 5 · RG2 대기 5 s · 잡힘 확인)이 없고, 대신 `wide_grip`(110 mm · 30 N) · `finger_length_tall_mm: 215` · `refit_by_size` · 상자 위 촬영 재적재(`BOX_POSE=auto`) · `alt` 대체 집기 · `carry_steps`(벽 넘기)가 있음.
- 팀원 `pack_server` 도 물건마다 `pick_test.execute_pick` 을 부름 → 연결 지점은 `measure_and_replan`.
- 찾은 문제: 팀원 코드는 `vision` 을 켜면 촬영 후 `replan_with_item` 이 `after_look_steps → transfer_steps` 로 단계를 다시 만들어 **상자 벽 넘기(`carry_steps`)가 빠짐** (`pick_test.py:160-171`). 지금은 `vision.enabled: false` 라 드러나지 않음.
- 내 환경에서 돌리기 막힘: `yolo_real.sh` 가 `~/cobot2_ws/install/setup.bash` 를 4 곳에서 씀 (내 두산 패키지는 `~/ws_cobot_pjt/ws_dsr`), `.phase2-venv` 가 원본 링크라 빠짐. 둘 다 아직 안 고침.

### 3. 연결 설계 결정 (사용자)
- 확정: 내 코드 흐름(`ws/src/`)은 바꾸지 않는다. `yolo_real_final/` 은 팀원 사본이라 고쳐도 됨 (다른 기능은 깨지면 안 됨).
- 확정: 흐름 = 노드 시작 시 그리퍼 setup 1 번 → 관찰 스캔 → 물건마다 [촬영 → `refine_item` → `measured_pose` → `with_com_shift` → `pose_task` → 안전 검사 → 잡기 → (눕힘이면 수직 복귀) → 상자 → 놓기] → 끝나면 home. 테스트 전용 단계(물건 1 개 · 작업대 높이 검사, `pause_at_grasp`, 감독 시험 정지)는 뺀다.
- 확정: 안전 검사(`check_reachable` · `check_lying_approach` · `GRASP_FAILED`)에 걸리면 **y/n 팝업** → y 는 **저속(`slow_vel_mm_s`)** 으로 그대로 진행 + WARN 로그, n 은 그 물건 건너뛰기. IK 실패는 y 여도 두산이 거부 → 실패 처리. 팝업은 나중 단계 (`PlanConfirm` 방식 참고). y 진행 시 비상정지 앞에 사람.
- 확정: 누운 초코비는 내 방식(30° + 깊이 50). 위치 제약(x ≈ 600, y −100 ~ −120)은 팀원용 정리에 적는다.
- 확정: `cobot2_sim` 은 그대로 복사, `pack_server` 를 yolo venv + `PYTHONPATH` 로 띄운다.
- 확정: 손끝 길이는 내 방식(206 + 여유 5). 팀원 215 설정은 지우지 않음 (내 `pose_task` 가 높이를 다시 계산하므로 이중 적용 아님 — AI 가 처음에 "이중 적용"이라 잘못 말했다가 정정).
- 확정: `wide_grip` 은 계획 단계 미리 검사용으로 켜 둔다 (끄면 93 + 20 > 110 으로 `GRIP_WIDTH_EXCEEDED`, 내 흐름까지 오지 못함).
- 확정: 내 자세 설정(`pose_grip_force_n` · `lying_depth_mm` · `lying_com_shift_mm` · `yaw_symmetry_deg`)을 팀원 `robot.yaml` `items` 로 옮긴다. `/pack` 에는 첫 자세가 없으므로 촬영에서 잰 자세(`measured_pose`)를 첫 판정으로 쓴다.
- 확정: 쥐는 힘 · `squeeze` 는 내 값 (다이제 8.9, 초코비 · 초코픽 6.1 N). 팀원은 세운 초코비가 벽을 넘다 8 N 에서 떨어져 15 N 으로 올렸음 → 팀원용 정리에 위험으로 적는다.
- 확정: 기울여 잡은 물건은 (b) 수직으로 되돌려 옮긴다. 이후 AI 가 "놓을 때 넘어지는 방향을 계산으로 보정할 수 있다"를 정정 — 꼭짓점이 아래라 방향이 무작위 (±25 mm 추정). **b2(상자 위에서 다시 30° 기울여 내려놓기) 로 바꿀지 사용자 답 대기.**

### 4. `yolo_real_final/` 수정 (진행 중, 빌드 · 실행 안 함)
- `ws/src/cobot2_sim/` 복사 (20 MB, 원본과 `diff` 같음). colcon 패키지 아님 (`package.xml` 없음).
- `cobot2_bringup/profiles.py`: `pose_grasp_runtime()` 추가 → `pack_server` 를 `~/.venvs/yolo/bin/python`(mujoco 3.9.0 · pymodbus 3.6.9) 로, `PYTHONPATH` 앞에 `<repo_root>/ws/src/cobot2_sim` (기존 값 뒤에 유지). 시험 2 개 추가 → `cobot2_bringup` 19 → 21 passed.
- `robot_control`: 내 `vision_refine` · `dsr_safe` · `executor` · `rg2_reader` · `gripper` 로 교체 (팀원 쪽에만 있는 줄은 예전 버전뿐임을 diff 로 확인), `pose_trials.py` · `lying_table_trial.py` 복사, `task.py` 에 `grasp_pose` · `tool_tilt_deg` 추가 (`pose_quat` 유지), 시험 3 개(`test_gripper` · `test_vision_refine` · `test_dsr_safe`) 교체.
- 시험: `robot_control` 기준선 13 failed / 169 passed → 13 failed / 181 passed (실패 13 개는 원본과 같은 목록). 다른 패키지 원본과 결과 같음.
- 아직 안 함: `pick_test.measure_and_replan` 합치기, 촬영 후 벽 넘기 복구, `pose_task` 놓는 높이를 상자 기준으로, 기울여 잡은 물건 상자 놓기 단계, `robot.yaml` (자세 설정 · `vision.enabled` · `gripper.status_read`), y/n 팝업.
- 백업: `/tmp/claude-1000/s/217146439675/scratchpad/yrf_backup/` (재부팅 시 사라질 수 있음). 원본은 `~/Downloads/yolo_real_final/` 에 그대로.

### 5. 잔차 RL 영상 · 시뮬 사진 (16:37 · 16:42)
- 학습 기록 보는 법 확인: 맥 DB `cobot2_mac_results_2026-12-03/cobot2_rl_runs/rl_results_mac.sqlite` (`rl_report` 에 경로 지정), TensorBoard `…/2026-12-03_0023_residual7/tb`, 영상 `tools/play_residual_policy.py`. 학습 중 영상은 없음 (메모리 때문에 끔).
- 최종 평가 283/300 (94.3 %) 실패 17: 오레오 end 9 · 마이쮸 side 3 · 초코송이 flat 3 · 초코비 standing 2.
- 영상 `~/residual7_videos/잔차RL_7종_성공실패.mp4` (2 분 41 초): 7 종 성공 14 판 + 실패 3 판, 17 판 모두 맥 기록과 같은 결과로 재현. 로그 `~/residual7_videos/log.txt`.
- 시뮬 장면 사진 4 장 `~/sim_scene_photos/` (로봇 · 작업대 · 상자 B002 · 7 종).
- 스크립트는 스크래치패드에만 있음 (`play_showcase.py` · `snap_scene.py`, 재부팅 시 사라질 수 있음).

### 6. 실물 시험 — RG2 쓰기 실패 (run_log 16:47 ~ 17:10, 17 회)
- 16:47 Ctrl+C 중단 뒤 16 회 중 15 회 `중단: RG2 힘 쓰기 실패 (반환값 -1)`, 1 회 `실행 대상 없음 · 계획 거절 1`. 그 전 16:03 ~ 16:08 은 성공 3 · `OUT_OF_REACH` 2.
- 확인: RG2 자체는 응답 (`rg2_read_check.py`, 폭 86.2 mm), 핑 정상, `add_modbus_signal` 은 성공 · `set_modbus_output` 만 −1.
- 한 일: 컨트롤러의 RG2 신호 4 개를 `config_delete_modbus` 서비스로 삭제 (모두 `success=True`) → 다시 실행해도 같은 오류.
- 원인 후보 (추정): `/dsr01/OnRobotRGControllerServer` 가 16:46:48 에 새로 떠서 RG2(192.168.1.1:502)에 Modbus 연결을 붙잡고 있음 → `pick_test` 의 pymodbus 상태 읽기까지 연결이 3 개. 노드 종료(`kill 162032`)는 사용자 답 없이 보류. 해결 확인 안 함.

### 7. 팀 전달 zip 2 개
- `~/RL종합_2026-12-04.zip` (23.4 MB): 12-03 묶음 + `실물결과/RL_설정_진행_결과.html` + `실물적용코드/`(`real_advisor` · `real_grasp` · `pick_residual` · `pose_trials` + 시험 3 개) + README "실물 결과" 절. 학습 중간 기록(`tb/` · 체크포인트 · `episodes.jsonl`)은 제외 (12-03 묶음에도 없음). 비밀값 검사 통과.
- `~/제어코드_2026-12-04.zip` (247 KB): README + `제어코드_안내.html/.md` + `코드/robot_control` · `코드/manual_control`. `cobot2_gazebo`(최종 흐름에서 안 씀) · `pack_control_sim`(계획 파트 것) 제외. 비밀값 검사 통과.
- 팀 RL 저장소(`~/rokey2_ws_rl/cobot2` develop_RL, 로컬 `97f59e7`)에 아직 없는 것: `real_advisor.py`, `real_grasp.py` 변경, 시험 3 개, `robot_control` RL 연결.

### 8. 제어 코드 안내 문서 (17:54)
- 대상: 결과 보고서 담당 + 제어 담당 본인 이해용.
- 내용: 물건 1 개 흐름도, 파일 지도(35 개 역할별), 단계별 핵심 코드 13 개(발췌 + `파일:줄` + 두산 API 설명), 실물 조정 `robot.yaml` 표, 다른 파트와 주고받는 것, 보고서용 추천 코드 5 개, 한계.
- 결과 코드 변환 표 · `prepare()` 설명은 코드와 달라 고침. HTML 은 브라우저로 열어 보지 않음.

### 9. RL 회고 논의 (결정 아님, 보고서 "아쉬운 점 · 개선할 점" 재료)
- 가장 큰 원인: 실물 측정(손끝 길이 · RG2 멈춤 시간 · 쥐는 힘 한계)을 학습 전에 못 해 시뮬이 추정값으로 만들어짐. 실물 차이는 학습 뒤(12-03 ~ 12-04)에 드러나 규칙 값으로 고침.
- 베이스라인을 정확히 만든 방향은 맞았음 (1 차 73 % = "+10 mm 규칙" 이었음을 밝혀 냄, 잔차 RL 이 규칙에 빠진 손끝 보정을 찾아낸 진단 역할).
- 관측 · 랜덤화 · 보상(미끄러짐 · 시간 초과 벌점)은 했음. 못 한 것: 한 판에 결정 1 번(닿기 전), yaw · 긴 축 칸 꺼짐, 상한(시뮬 +20 · 실물 +10), 상자 벽 넘기 · 찌그러짐이 시뮬 평가에 없음 → 정책이 힘을 19/26 회 낮춤.
- 시뮬 상한은 실패 원인이 아니었음 (상한 닿은 판은 성공, 실패 판은 상한 밑). 실물 +10 상한은 정책 출력을 잘랐음 → 손끝 실측 후 올려 볼 수 있음.
- 보고서 문장 예: "실물 측정 → 시뮬 반영 → 학습 → 실물 확인을 짧게 반복해야 한다."

## 결정한 것
- 확정: 통합 잡기 = PPO OFF. 발표 표현 "실물에서는 OFF 가 더 나았다" (수치 함께).
- 확정: 3 장의 연결 설계 전부 (y/n 팝업 · 저속, 초코비 내 방식, `cobot2_sim` 복사 + yolo venv, 206 + 5, `wide_grip` 유지, 자세 설정 이전, 내 힘 값, (b) 수직 운반).
- 확정: "초코비를 강화학습으로 잡았다"고는 말하지 않음 (AI 권고에 사용자 동의). 표현: 시뮬 91 → 94 %, 실물 초코비는 ON 이 더 안정적으로 보였으나 횟수가 적음.
- 대기: 누운 초코비 b2 (상자 위에서 다시 기울여 내려놓기).

## 산출물
- `yolo_real_final/ws/src/cobot2_sim/` (복사), `yolo_real_final/ws/src/cobot2_bringup/cobot2_bringup/profiles.py`, `…/test/test_profiles.py`
- `yolo_real_final/ws/src/robot_control/robot_control/{vision_refine,dsr_safe,executor,rg2_reader,gripper,pose_trials,lying_table_trial,task}.py`, `…/test/{test_gripper,test_vision_refine,test_dsr_safe}.py`
- `history/history_제어/2026-12-04_제어코드안내/제어코드_안내.md` · `.html` · `만들기/make_html.py`
- 저장소 밖: `~/RL종합_2026-12-04.zip`, `~/제어코드_2026-12-04.zip`, `~/residual7_videos/`, `~/sim_scene_photos/`

## 참고 자료
- 팀원 통합 폴더 사본: `~/Downloads/yolo_real_final(.zip)` (출처 팀원, 라이선스 팀 내부)
- 두산 `DSR_ROBOT2.py` (`~/ws_cobot_pjt/ws_dsr/src/doosan-robot2/dsr_common2/imp/`): `add_modbus_signal` · `del_modbus_signal` · `set_modbus_output` 반환값 (`result.success` False → −1)

## 다른 파트 영향
- 통합: `yolo_real_final` 에 제어 잡기를 붙이면 `pack_server` 가 yolo venv 로 뜸 (`cobot2_bringup` 빌드 필요). 계획 PPO 사용 여부(`ALGO=exact`)는 계획 파트와 정할 것.
- 통합 · 계획: 팀원 코드에서 `vision` 을 켜면 상자 벽 넘기가 빠지는 문제 (2 장) — 연결 작업에서 고칠 예정.
- 통합: 세운 초코비를 6.1 N 으로 벽 넘어 옮길 때 떨어질 수 있음 (팀원은 15 N).

## 미해결 · 질문
- RG2 `set_modbus_output` −1: `OnRobotRGControllerServer` 를 끄면 해결되는지 확인 안 함.
- 누운 초코비 b2 여부 (사용자 답 대기).
- `yolo_real.sh` 의 `~/cobot2_ws` 경로 → `DSR_WS` 변수로 바꿀지 (AI 제안 A, 답 대기), `.phase2-venv` 새로 만들지.
- `pack.timeout_s` 280 초: 물건마다 촬영이 늘어 넘을 수 있음 → 실물에서 시간 재기.

## 다음 할 일
1. RG2 −1 해결: `OnRobotRGControllerServer` 종료(`kill <PID>`) 후 `pick_test` 재실행 → 안 되면 컨트롤러 재부팅.
2. 누운 초코비 b2 결정 → `yolo_real_final` 연결 계속: `pick_test.measure_and_replan` 합치기(촬영 자세를 첫 판정으로), 촬영 후 벽 넘기 복구(`PlannedPick` 에 벽 넘기 계산 함수 저장), `pose_task` 놓는 높이 상자 기준, 기울인 물건 상자 놓기 단계, `robot.yaml` 자세 설정 · `vision` · `status_read`, 그다음 y/n 팝업.
3. 시험 기준선(13 failed) 유지 확인 → 빌드 안내: `cobot2_bringup` · `robot_control` (yolo_real_final/ws).
4. `yolo_real.sh` 경로(`DSR_WS`) · `.phase2-venv` 정리 후 실물 1 개 시험 (저속 · 비상정지 대기).
5. 팀원용 정리 문서: 초코비 위치 제약 · 세운 초코비 힘 위험 · 누운 채 상자 놓기(사람이 맞춤).
6. zip 2 개 팀원에게 전달 (사람), 제어 안내 HTML 브라우저 확인, 스크래치패드 스크립트(`play_showcase.py` · `snap_scene.py`) 보관할지 결정.

## 새 세션 시작 메모
- 먼저 이 파일 "다음 할 일" 1 → 2 순서. 연결 작업은 `yolo_real_final/` 안에서만 하고 `ws/src/` 는 읽기만.
- `yolo_real_final` 시험 실행: `cd yolo_real_final/ws/src/robot_control && PYTHONPATH="<src 패키지들>:$PWD/../cobot2_sim:$PYTHONPATH" ~/.venvs/yolo/bin/python -m pytest -q test` (기준 13 failed / 181 passed).
