# 학습 방향 재검토 · Gazebo/MuJoCo 가상환경 · ACT 분석

- 파트: 제어
- 작업자: (제어 담당)
- 일시: 2026-11-30 16:50 ~ 2026-12-01 07:25 (중간 시각 대부분 기록 안 함)
- 사용 AI: Claude Opus 5.5 (Claude Code) + Codex CLI (읽기 전용 5회: 설계 핵심 초안 1 · Gazebo 느림 분석 1 · 규칙 vs 학습 반박 검토 2(1회는 세션 종료로 결과 없음) · 이전 조사 9건은 앞 history)

## 목표
1. Codex 가 이어 작업할 수 있게 도구 · 문서 정리
2. 강화학습 · 모방학습 설계 핵심 정리, 가상환경(Gazebo · MuJoCo) 방향 정하기
3. 팀원 ACT(모방학습) 실행 오류 · Gazebo 느림 분석
4. "규칙 기반으로 되는데 왜 학습을 쓰나" 재검토

## 한 일
- **Codex 스킬**: `~/.claude/skills` 24개를 `~/.codex/skills/` 로 복사 (symlink 는 실제 파일로). Claude 전용 도구를 쓰는 스킬(브라우저 · computer-use · docs · deep-research 등)은 Codex 에서 일부 안 됨 [추정]. 플러그인 스킬(caveman 등)은 복사 안 함
- **설계 문서**: `설계_강화학습_모방학습_핵심.md` (Codex 초안 → Claude 확인, 링크 상대경로로 변환)
- **코드 규모 확인**: `robot_control` 본체 5,087 줄 + 시험 2,348 + `robot.yaml` 363 + `manual_control` 315. `/pack` 핵심 경로 9개 파일 약 2,390 줄
- **Gazebo 환경 확인** [확인됨]: Gazebo Sim 8.15, `ros-jazzy-ros-gz` 1.0.25, `ros-jazzy-gz-ros2-control` 1.2.20, 협동1 `my_m0609_rg2_camera.urdf.xacro` · `my_m0609.gz_ros2_control.xacro` · `new_bringup.launch.py`(`gz` 인자)
- **Codex 모델** [확인됨]: 설정 `gpt-6-sol`(Legacy) + `medium`. 목록에 `gpt-6.2-sol` · `gpt-6.2-astra` 등. 제안: 구축 · 디버깅 `gpt-6.2-astra` + `high`, 단순 작업 `gpt-6.2-sol` + `medium` (설정 안 바꿈)
- **ACT 실행 오류 분석** (`./ws/src/cobot2_gazebo/run.sh mode:=act steps:=450`, 00:50 사용자 실행 1회, 약 5분 뒤 실패)
  - `ValueError: ACT target outside the simulated work area: [0.4658 -0.1262 0.0395]`
  - 원인 [확인됨]: `cobot2_sim/cobot2_sim/act_oreo.py` 143~145 줄 z 하한 0.04 m, ACT 목표 z 39.5 mm. 작업대 z 34.5 mm(`ㄴㅇㅇㄴ.md`) 이라 정상 잡는 높이로 보임 → 하한이 너무 빡빡 [추정]
- **Gazebo 실시간 비율 2%** (Codex 분석 + Claude 확인)
  - [확인됨] `~/.gz/rendering/ogre2.log` `GL_RENDERER = llvmpipe` (CPU 소프트웨어 렌더링)
  - [확인됨] `rokey` 가 `video` · `render` 그룹에 없음 → `/dev/dri` 사용 불가. `i915` 드라이버는 로드됨 (Intel UHD 620 사용 가능)
  - 다음 원인 후보: GUI · 고밀도 외형 메시, 팔 충돌 메시(`link_2` 33,290 삼각형), 물리 스텝 기본 1 ms, RGB-D 15 Hz
- **MuJoCo 모델 확인** [확인됨]: `cobot2_sim/assets/robot.xml` 손가락이 geom 하나(충돌용 `inner_finger.stl`)로 외형 · 충돌 겸용 → MuJoCo 볼록 껍질로 손끝 뭉뚝. `equality` 로 RG2 연동은 되어 있음, 마찰 · condim 설정 없음
- **ACT 설정 확인** [확인됨, `모방학습/train_config.json` · `config.json` · `ㄴㅇㅇㄴ.md`]: LeRobot ACT, ResNet18, chunk 100, 시연 5개(오레오, 손 직접교시, 2,801 프레임, 15 fps), 3,000 스텝. 입력 손목 RGB 320×240 + 상태 7, 출력 절대 TCP 목표 + 쥐기. 실물은 10 단계마다 재추론, 4 mm 자르기 `speedl`. 데이터셋은 팀원 PC 에 있음 (이 PC 에 없음)
- **규칙 vs 학습 반박 검토** (Codex): `조사_강화학습_원본/10_규칙vs학습_반박검토.md`

## 결정한 것
- (사용자, 확정) 이후 작업은 Codex 로 (Claude 토큰 절약)
- (사용자, 확정) 모방학습 모델을 강화학습으로 조정하는 방향
- 같은 날 Codex history: `2026-12-01_0010_Gazebo-공식M0609전환방향.md`, `2026-12-01_0042_Gazebo-포장환경-통합구성.md`
- (사용자) MuJoCo 모델 품질 문제로 Gazebo 로 가상환경 재구축 시작 (Codex 가 `ws/src/cobot2_gazebo` 작업 중). 이후 MuJoCo 개선 여부는 미정
- (사용자) 성공 조건은 잡기 하나로는 부족 → ① 잘 잡음 ② 상자 위까지 이동 ③ 덜컹거림 없음 (덜컹거림 관찰 — Codex 기록 `2026-12-01_0010` · 일일정리 B2 는 MuJoCo ACT 재생에서, 실물 여부 확인 안 함. 사용자: 로봇 고장 위험)
- (제안) 알고리즘: 모방학습 모델 고정 + Residual SAC (+ 시연 버퍼, RLPD), PPO 는 느린 시뮬레이터에 안 맞음
- (제안) 빼빼로 행동 축: Δ닫는 방향 ±8 mm (한쪽 여유 10.5 mm) · Δz −5 ~ +10 mm, 성공 = 들고 2초 뒤 +30 mm
- (제안, Codex 권고) **실물 강화학습은 이번에 제외, 기존 오레오 ACT 를 규칙 기반과 비교하는 영상 정책 실험** 으로 범위 축소. Claude 도 동의 (빼빼로가 다른 경로에서 3번째에 성공한 기록이 있어 "규칙 실패 보완" 논리가 약함)

## 산출물
- `history/history_제어/설계_강화학습_모방학습_핵심.md`
- `history/history_제어/조사_강화학습_원본/10_규칙vs학습_반박검토.md`
- `~/.codex/skills/` 24개 스킬 (작업 폴더 밖)
- (작업 폴더 코드는 Claude 가 고치지 않음. `cobot2_gazebo` · `cobot2_sim` 는 Codex · 사용자 작업)

## 참고 자료
- `ㄴㅇㅇㄴ.md` (ACT 입출력 · 시뮬레이터 대응값), `모방학습/` (ACT 체크포인트)
- `Phase2_수학계획.html` (공통 제안)
- arXiv 2509.19301 (Residual Off-Policy RL for Finetuning BC) [확인됨: 제목], 2407.16677 ResiP, 2302.02948 RLPD
- Codex 원본 · 조사: `history/history_제어/조사_강화학습_원본/`

## 다른 파트 영향
- 공통 · 통합: 동작 학습(모방 · 강화)이 평가표 필수인지 확인 필요. 결정사항 학습 트랙은 YOLO · LLM 만
- 모방학습 담당 팀원: 시연 데이터 위치(팀원 PC), 시연 5개 → 20~30개, 그리퍼 폭 기록값 확인, temporal ensembling 여부
- `cobot2_sim` (`act_oreo.py` z 하한 0.04) 수정 필요 — 작성자 확인

## 미해결 · 질문
- 평가표가 요구하는 것: 학습 사용 / 동작 정책 학습 / 언어 조건부 VLA
- 덜컹거림이 규칙 동작에서인지 ACT 실행에서인지, 몇 초 간격인지
- 그룹 추가 후 Gazebo 실시간 비율 (사용자 실행 필요)
- RG2 손끝 패드 치수 (MuJoCo 충돌 박스용)
- 빼빼로 실패 원인 (위치 · 높이 · 닫힘 궤적)

## 다음 할 일
1. 평가표 확인 → 방향 확정 (Codex 권고: 오레오 ACT vs 규칙 비교)
2. `sudo usermod -aG video,render rokey` → 다시 로그인 → `grep GL_RENDERER ~/.gz/rendering/ogre2.log`, `gz topic -e -t /stats -n 1`
3. `act_oreo.py` z 하한을 작업대 기준으로 (예: 34.5 + 3 mm) + 범위 밖이면 노드 종료 대신 시행 실패로 기록
4. 덜컹거림 로그: 원시 목표 · 제한 후 명령 · 실제 TCP · 시각 동시 기록
5. ACT 시연 데이터 받아 떨림 · 멈춤 · 그리퍼 폭 분석 (Codex)
6. 새 세션에서 이 파일부터 시작 (이 세션은 너무 김)
