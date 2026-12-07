# 제어 코드 읽기와 `PackServer` 실행 흐름

- 파트: 제어
- 작업자: ysm0066
- 일시: 2026-12-03 20:48 KST (정리 시각)
- 사용 AI: Codex (GPT-6)

## 목표

계획 노드의 `/pack` goal이 제어 서버에 도착한 뒤, 물건 하나를 집어 상자에 놓는 로봇 명령까지 추적한다. 파일을 큰 역할 단위로 나누고, 핵심 함수부터 블록과 호출 단위로 좁혀 읽는다.

## 한 일

- 팀 결정사항, 인터페이스, Phase 흐름도와 history의 Markdown 176개를 훑었다. 이전 코드 읽기 기록에서 `executor.py`와 `motion_steps.py`를 다룬 것을 확인했다.
- 확인 당시 제어 Python 파일 32개를 적재 실행, 하드웨어·안전, 데이터·좌표, 카메라·인지, 특수 동작, 측정·진단, 결과·설정으로 분류했다. 정리 시점의 작업본은 33개, 6,258줄이다. 추가 확인한 `lying_table_trial.py`는 20:10 실물 감독 파지 기록의 산출물이다.
- `pack_server.py`를 `main()`, `PackServer`, `GoalRunner`, `StepWatcher`로 나눠 읽었다. `main()`은 설정·장비·ROS 서버를 준비한다. `PackServer.execute()`는 요청에서 계획을 꺼내 `plan_goal()`로 변환하고, `GoalRunner.run()`에 실행을 맡긴다. `GoalRunner`가 물건마다 만든 `StepWatcher`는 동작 직전 취소·시간을 확인하고 단계가 바뀌면 진행을 보고한다.
- 동작 예시로 `task.poses['grasp']`가 `motion_steps.py`에서 `MOVE_LINE` 단계가 되고, `executor.py`와 `robot.py`를 거쳐 두산 `movel()` 호출로 이어지는 것을 소스에서 확인했다.
- `claude-mem:smart-explore` 호출은 Tree-sitter CLI 누락으로 실패했다. 파일 분류와 줄 번호는 로컬 Python AST 및 소스 읽기로 확인했다. Git 저장소 상태는 확인하지 못했다.

## 결정한 것

- 학습 목표는 이틀 동안 제어 파일의 역할을 한 번씩 확인하고, 기본 `/pack` 경로를 실제 로봇 명령까지 설명하는 것이다. 팀 설계 변경은 없다.
- 새 파일은 처음부터 import를 모두 읽기보다 핵심 함수에서 시작한다. 각 블록에서 무엇을 받아 무엇을 돌려주고 누가 다음으로 호출되는지 확인한다.

## 산출물

- 이 history 기록과 대화의 파일 분류 및 코드 읽기 안내.

## 참고 자료

- `ws/src/robot_control/robot_control/pack_server.py`의 `PackServer.execute()`와 `GoalRunner.run()`.
- `ws/src/robot_control/robot_control/pack_plan.py`, `grasp_geometry.py`, `motion_steps.py`, `pick_test.py`, `executor.py`, `robot.py`.
- `ws/src/packing_interfaces/action/Pack.action`과 `msg/PackingItem.msg`.
- `history/history_제어/2026-12-02_1859_맥결과반영-기준선v1.6-잔차RL2차94-executor이해.md`.
- `history/history_제어/2026-12-03_2010_Codex_눕힌다이제초코비_감독파지.md`.

## 다른 파트 영향

- 없음.

## 미해결 · 질문

- `pack_plan.py`의 큰 덩어리를 나눠 설명하는 작업부터 이어갈 예정이다.
- 이번 코드 읽기 세션에서 빌드, 테스트 및 실물 로봇 실행은 확인 안 함.

## 다음 할 일

1. `ws/src/robot_control/robot_control/pack_plan.py`를 입력 변환(`GoalItem`), 상자 좌표계(`BoxFrame`), 물건·놓기 목표 변환, 실행 계획 조립(`GoalPlan`, `plan_goal()`), 특수 동작으로 나눠 본다.
2. `plan_goal()`에서 물건 하나를 골라 `pick_item_spec()`과 `place_target_for()`가 무엇을 돌려주는지 확인한다. 이어 `build_pick_place_task()`, `check_task()`, `pick_place_steps()`까지 읽는다.
3. 각 단계에서 집을 위치와 놓을 위치의 좌표계 및 단위를 짚는다. 이후 `GoalRunner._run_pick()`과 `execute_pick()`을 통해 계산 결과가 실제 명령으로 넘어가는 지점을 복습한다.
