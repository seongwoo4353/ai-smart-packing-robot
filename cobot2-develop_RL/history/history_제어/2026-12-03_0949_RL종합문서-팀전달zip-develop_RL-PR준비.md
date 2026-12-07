# RL 종합 문서 · 팀 전달 zip · develop_RL PR 준비

- 파트: 제어
- 작업자: ysm0066
- 일시: 2026-12-03 09:49 ~ 11:05 KST
- 사용 AI: Claude (Claude Code, claude-opus-5-5)

## 목표
결과 보고서를 쓰는 팀원에게 줄 강화학습(잡기 잔차 RL) 종합 자료를 만들고(문서 · 그림 · 표 · 모델 · 기준선 · 코드 묶음), 제어 작업을 `develop_RL` 에 PR 로 올릴 준비를 한다.

## 한 일
- **종합 문서 구성 검토**: 처음 5개 항목(흐름 · 결과표 · 학습곡선 · 실물 자리 · 시뮬 구성)만으로는 근거가 약함 → 성공 판정 기준, 평가 방법(같은 seed 짝 비교 · McNemar), 기준선 버전표, 실패 분석, RL 이 배운 보정값, 보상 · 패널티 · 제약 변화와 꼼수(reward hacking), 한계를 추가하기로 함
- **수치를 DB 에서 다시 계산** [확인됨]: 맥 `rl_results_mac.sqlite`(run 24, 판 28,186) · 노트북 `~/cobot2_rl_runs/rl_results.sqlite`
  - 규칙 v1.6 7종 `2026-12-02_2312_rule_residual7` 272/300 vs 정책 `2026-12-03_0109_policy_residual7` 283/300, 순번 짝 300개 물건 · 자세 불일치 0, 좋아짐 12 · 나빠짐 1 · 둘 다 성공 271 · 둘 다 실패 16 (맥 기록과 일치)
  - 기준선 계단: 3종 v0 61 → v1 65 → v1.1 76 → v1.2~1.4 81 → v1.5 75 → v1.6 84 %, 7종 v1.1 80 → v1.6 91 %
  - 실패한 시도: 접근 RL 1차 평가 0/70 ×4 (규칙 40 %), 커리큘럼 100만 결정 평가 0/70 ×20 (규칙 69 %), 맥 일반 PPO 0 → 57 % (규칙 61 %), 잔차 1차 72~73 % (규칙 61 %)
- **바로잡은 것**: 이전 설명 "규칙 61 → 91 %" 는 3종 · 7종을 섞은 비교였음 → "3종 61 → 84 %, 7종 80 → 91 %". 잔차 1차 학습량은 약 9,500판 (13,500 아님). v1.6 은 평가 배치 구성이 바뀜(화면에 다 보이는 배치만) → v1.5 → v1.6 상승 일부는 어려운 배치가 빠진 영향
- **잔차 1차의 실제 기여** [기록 1052]: RL 의 "+10 mm" 만 규칙에 넣은 v1 규칙 71 % vs RL 73 % → 5 : 3, p = 0.73 (차이 없음). 가치 = 빠진 손끝 보정 발견
- **그림 10장 · 표 9개 생성**: `make_figures.py` (그림 1~7 · csv), `make_sim_images.py` (MuJoCo 화면 없이 EGL 렌더링, `mujoco.mj_step` 을 스크립트 안에서만 감싸 프레임 녹화 — 시뮬 코드 수정 없음), `make_photo_figures.py` (실물 `IMAGES/` · `history_인지/2pazedata_jpg/` 사진 + 시뮬)
  - 그림 8c: seed 100103 (세운 다이제) 재실행 → 규칙 unstable (미끄러짐 3.50 mm) / 정책 success (깊이 +4.5 mm · 기울기 +3.3° · 힘 +0.06, 2.58 mm). 기준 3 mm 근처 판 [확인됨, DB 값과 일치]
- **본문 · README · zip**: `RL종합_보고서용.md` 8장, md → html 변환(그림 base64 포함, 한 파일), `~/RL종합_2026-12-03.zip` 23.3 MB (문서 · 그림 · 표 · 최종 모델 · 기준선 csv + DB 2개 · 핵심코드 · 시뮬코드 · 근거기록 9개). headless Chrome 으로 html 확인, 압축 푼 폴더에서 `play_residual_policy.py --help` 실행 확인, 비밀 정보 검사 통과
- **develop_RL 확인 (`~/rokey2_ws_rl/cobot2`, 읽기 전용)**: `develop_RL` 은 원격과 같음. `cobot2_sim` 없음, 팀원 `rl_stack` · `history_제어/shin_RL/` 있음
  - `robot_control` 다른 파일 10개 (수정 6 · 새 4). HOTEASIK 11-29 수정(`finger_push`, #42 폭 89)은 작업 폴더에도 이미 있음 → 덮어써도 잃는 것 없음
  - `robot_control` 을 쓰는 다른 패키지 = `pack_control_sim` 뿐. 쓰는 함수는 안 바뀜. 테스트 25 passed (공유 · 작업 폴더 robot_control 둘 다)
  - `box_frame`: develop · develop_RL 모두 `config`. 계획은 `box_pose` 를 항상 보내지만 팀 버전은 실측값으로 움직이고 계획 값은 비교 경고만. `plan` 은 11-29 사용자 작업 폴더 변경
- **문서 수정**: `ws/src/robot_control/README.md` · `docs/계획파트_연결안내.md` YOLO 준비 안내 v8 → v11 (robot.yaml 과 맞춤)
- **테스트 (작업 폴더)**: `cobot2_sim` 59 passed / `robot_control` 164 passed · 2 failed (flake8 · pep257 스타일, 공유 버전도 실패. 공유 버전은 기능 테스트 `test_goal_to_tasks_follows_plan_axes` 도 실패 → 작업 폴더 버전은 통과)
- **PR 준비 (사용자 실행)**: 브랜치 `ysm0066_rl_residual`, rsync 미리보기 2회 (1회차 홈 폴더에서 실행 · `자료/*.zip` 패턴이 하위 폴더 zip 을 못 막음 → 2회차 정상), 실제 복사 후 `git status` 확인: 삭제 0 · robot_control 10 · 기존 history 수정 1 · 새 항목 45 · `sim_frames` · mp4 · `cobot2_mujoco_*.zip` 0. 커밋 메시지 · PR 설명 작성. `gh` 미설치 → 웹에서 PR
- 실행 횟수: `make_figures.py` 6회 (전부 성공, 1회차 한글 폰트 경고), `make_sim_images.py` 7회 (성공 6, 실패 1: 렌더 폭 1600 > 버퍼 1024), `make_photo_figures.py` 3회 (성공 2, 실패 1: `cobot2_sim_venv` 에 matplotlib 없음), `make_package.py` 1회 성공

## 결정한 것
- (확정, 사용자) 그림 1~6 + 7 · 8 모두 만들기, 실물 사진은 `IMAGES/` · `history_인지` 사진 사용
- (확정, 사용자) 팀 전달은 zip 묶음 (문서 md · html + 그림 · 표 + 모델 · 기준선 · DB + 코드)
- (확정, 사용자) RL 작업은 `develop_RL` 에 모두 모은 뒤 나중에 `develop` 에 반영 → `robot_control` Phase 1 변경도 이번 PR 에 포함
- (확정, 사용자) `grip_measure` 안전 문제 2개는 제어 전용이라 개인적으로 수정, PR 설명에 "실물 실행 전 수정 필요"
- (확정, 사용자) YOLO 는 v11 사용 → 문서 v11 로 수정
- (제안) 보고서 문구: "시뮬 정렬로 규칙 91 %, 잔차 RL 이 +3 %p (p = 0.003), 규칙에서 빠진 손끝 보정 발견"
- (제안) 신뢰도 보강: 실물 규칙 vs 잔차 10~20회 비교, 잔차 2차 seed 2~3회 반복 학습

## 산출물
- `history/history_제어/2026-12-03_RL종합/` — `README.md`, `RL종합_보고서용.md`, `그림/` (10장 + `sim_frames/` 164장 · 보내지 않음), `표/` (csv 9개), `만들기/` (`make_figures.py` · `make_sim_images.py` · `make_photo_figures.py` · `make_package.py`)
- `~/RL종합_2026-12-03.zip` (팀원 전달용, 23.3 MB)
- `ws/src/robot_control/README.md`, `ws/src/robot_control/docs/계획파트_연결안내.md` (v11 안내)
- 공유 `~/rokey2_ws_rl/cobot2` 브랜치 `ysm0066_rl_residual` (사용자가 복사 · 커밋 · push)

## 참고 자료
- 맥 결과 `cobot2_mac_results_2026-12-03/` (DB · run `2026-12-03_0023_residual7` · 맥_작업기록) — 그대로 사용
- 노트북 `~/cobot2_rl_runs/rl_results.sqlite`, `curriculum.txt` — 그대로 사용
- 실물 사진 `IMAGES/IMG_7987.webp` · `IMG_8018.webp`, `history/history_인지/2pazedata_jpg/IMG_4126.jpg` — 잘라서 사용
- 물건 크기 `ws/src/packing_planner/config/mongo_seed.json` — 그대로 사용
- 그림 색 · 규칙: Claude dataviz 스킬 기본 팔레트 — 참고

## 다른 파트 영향
- 결과 보고서 담당: `~/RL종합_2026-12-03.zip` 전달 필요 (사용자가 직접). 수치는 시뮬 결과, 같은 기준선 버전끼리만 비교
- 계획 파트: `box_frame: plan` 이면 goal `box_pose` 로 상자에 놓음 (실측은 비교 경고만) → PR 에서 확인 부탁
- 인지 · 통합 (`pack_control_sim`): YOLO v11 경로 `~/yolo_models/v11/best.pt`, `product_aliases` 의 `P004` 가 `pie` → `다이제`

## 미해결 · 질문
- `표/6a_보상패널티.csv` 의 "적용" 칸 일부(접근 진척 = 접근 RL 2차부터, 빈손 닫기 = 12-02 부터)는 기억 기반, 원본 확인 안 함 (본문 5.4 표에서는 뺌)
- PR 생성 · 리뷰 · 병합 결과 확인 안 함 (이 기록 시점에 사용자가 push · PR 진행 중)
- 실물 결과 없음 (문서 7장 "진행 중")

## 다음 할 일
1. PR 웹에서 생성 (base `develop_RL`, 리뷰어 계획 · 인지), zip 을 보고서 담당에게 전달
2. Codex 3 · 4번 (`2026-12-03_Codex지시문_real_advisor.md`): PR 복사가 끝난 뒤 실행 (도중 복사 금지), 지시문 A1 백업 먼저 → Claude 검토 → 5번 `pick_test residual:=on` 연결 → 다음 PR
3. `grip_measure` 안전 문제 2개 수정 → 실물 측정 (손끝 Z · RG2 폭 · 찌그러지는 힘)
4. (선택) 잔차 2차 seed 반복 학습 (맥), 실물 규칙 vs 잔차 비교 → 종합 문서 7장 · 그림 1 · 2 갱신 (`make_figures.py` 다시 실행)
