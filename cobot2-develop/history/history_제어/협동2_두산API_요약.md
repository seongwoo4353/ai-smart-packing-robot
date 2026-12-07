# 협동2 · ⑤ 동작 제어용 두산 API 요약

> 작성: 2026-11-26
> 기준: Doosan V2 Programming Manual **v2.12.1** (한국어) + 워크스페이스의 `DSR_ROBOT2.py`
> 매뉴얼: https://v2-manual.scroll.site/ko/v2-programming-manual/2.12.1/publish/-9 (함수 목차)
> ROS 2 소스: `src/doosan-robot2/dsr_common2/imp/DSR_ROBOT2.py`
>
> **매뉴얼(DRL)과 ROS 2(`DSR_ROBOT2`)는 완전히 같지 않다.** 표의 "ROS 2" 열은 `DSR_ROBOT2.py`에 `def`가 있는지 직접 확인한 결과다.

---

## 1. ⑤ 설계에 영향을 주는 핵심 사항

| # | 사항 | 설계 영향 |
|---|---|---|
| 1 | **힘·순응 제어는 시뮬레이션(에뮬레이터)에서 정상 동작하지 않을 수 있다** (매뉴얼 주의) | 닿음 감지 놓기·밀어 넣기는 **실제 로봇에서만** 검증 가능. 에뮬레이터에서는 위치 제어 흐름만 시험 |
| 2 | **`set_workpiece_weight`는 `DSR_ROBOT2`에 없다.** 매뉴얼상으로도 Auto 모드에서 충돌 감지·TCP SLF 검사를 끈 상태에서만 허용되고, 아니면 **SS1 보호 정지** | "잡은 뒤 무게 설정"은 **하지 않는다.** 무거운 물건은 속도·가속도를 낮추고 충돌 감도는 현장 설정으로 대응 |
| 3 | **`stop(st_mode)`는 `DSR_ROBOT2`에 없다.** `drl_script_stop`은 DRL 스크립트 정지용이고, 실패 시 `ret` 미정의 오류가 날 수 있는 코드다 | 모션 정지는 **`/<robot_id>/motion/move_stop` 서비스(`MoveStop`)를 직접 호출** (협동1 `putty_task_server`와 같은 방식) |
| 4 | 힘 함수(`set_stiffnessx`, `set_desired_force`)는 **`set_ref_coord`로 정한 전역 좌표계** 기준 | 순응 제어 전에 `set_ref_coord(DR_BASE)` 또는 `DR_TOOL`을 명시적으로 설정 |
| 5 | `set_desired_force`는 **접촉 대상 근처에서 `mod=DR_FC_MOD_REL`로 시작**하는 것을 매뉴얼이 권장 | 놓기 직전 높이까지 위치 제어로 내려간 뒤 힘 제어 시작 |
| 6 | **⚠️ `check_force_condition`은 ROS 2에서 조건 만족 시 `0`, 불만족·서비스 실패 시 `-1`을 반환한다.** 매뉴얼(DRL)의 True/False와 **반대**라서 `if check_force_condition(...):`이나 `while not ...:`로 쓰면 거꾸로 동작한다. 방향은 무시하고 크기로만 비교한다 | 반드시 `== 0` / `!= 0`으로 비교. 협동1 `sun_gear.py`에서도 같은 문제를 확인하고 주석을 남겼다 |
| 7 | `set_tcp(name)`은 **티치펜던트에 등록된 이름**을 부름 | 협동2용 TCP 이름을 TP에 등록하고 yaml에 기록 (협동1은 `GripperDA_v1`) |
| 8 | **`DSR_ROBOT2`의 모든 함수는 전역 노드 `g_node`로 `spin_until_future_complete`를 호출한다.** 액션 서버 노드가 executor로 돌고 있는 상태에서 같은 프로세스 안에서 부르면 충돌·멈춤 위험 | 협동1처럼 **액션 서버 노드와 로봇 동작 코드를 분리**(별도 워커 프로세스)하고, 정지·힘 해제·상태 조회는 서비스 클라이언트로 직접 호출 |
| 9 | `get_current_posx()`의 `ref` 기본값은 매뉴얼과 달리 **`DR_BASE`가 아니라 `set_ref_coord`로 정한 값**이다. 그런데 `DR_TOOL`은 허용하지 않는다 | 힘 제어 때문에 `set_ref_coord(DR_TOOL)`을 한 뒤 `get_current_posx()`를 부르면 **오류**. 항상 `get_current_posx(ref=DR_BASE)`처럼 명시 |
| 10 | 실패 시 반환값이 함수마다 다르다: `get_current_posx` → `0` (튜플 아님), `get_tool_force` → `-1` (리스트 아님) | `x, sol = get_current_posx()` 같은 바로 풀기는 실패 시 `TypeError`. 반환 타입을 먼저 확인 |
| 11 | `wait(second)`는 그냥 `time.sleep`이다 | 노드 콜백 안에서 쓰면 그동안 다른 콜백이 막힘 |
| 12 | ROS 2 `movej`/`movel`에는 매뉴얼의 `velx`, `app_type` 인자가 **없다.** 반대로 `amovej`에는 매뉴얼에 없는 `radius` 인자가 있다 | 매뉴얼 예제를 그대로 옮기지 말고 `DSR_ROBOT2.py` 시그니처 확인 |

---

## 2. 함수 요약

### 2.1 이동

| 함수 | ROS 2 | 요점 |
|---|---|---|
| `movej(pos, vel, acc, time, radius, mod, ra, ...)` | ✅ | 관절 이동. 속도 deg/s. `time` 지정 시 vel/acc 무시. 리턴 0 성공, 음수 실패 |
| `movel(pos, vel, acc, time, radius, ref, mod, ra, ...)` | ✅ | 직선 이동. 속도 mm/s. `ref` 생략 시 `set_ref_coord` 값(초기 `DR_BASE`) |
| `amovej(...)`, `amovel(...)` | ✅ | 비동기. 명령 직후 다음 줄 실행. `radius` 없음 |
| `mwait(time=0)` | ✅ | `mwait(0)` = 모션 끝날 때까지 대기 |
| `check_motion()` | ✅ | 0 IDLE · 1 INIT(연산 중) · 2 BUSY(수행 중). 매뉴얼 표기 "TBD" |
| `wait(second)` | ✅ | 시간 대기 [sec] |

블렌딩 반지름이 이동 거리의 1/2을 넘으면 V2.8 이상에서는 자동으로 1/2로 줄어든다.

### 2.2 좌표 · TCP · 현재값

| 함수 | ROS 2 | 요점 |
|---|---|---|
| `set_tcp(name)` | ✅ | TP에 등록된 TCP 호출 |
| `set_ref_coord(coord)` | ✅ | `DR_BASE` / `DR_WORLD` / `DR_TOOL` / 사용자 좌표계. 힘 함수의 기준이 됨 |
| `get_current_posx(ref=None)` | ✅ | `(posx, sol)` 반환. sol 0~7 = 자세 해. **ref 생략 시 `set_ref_coord` 값 사용, `DR_TOOL` 불가 → 항상 `ref=DR_BASE` 명시.** 실패 시 `0` |
| `get_current_posj()` | ✅ | 현재 관절각 |
| `get_tool_force(ref=None)` | ✅ | 툴에 걸린 외력 float[6]. ref 생략 시 `DR_BASE`. 단위 매뉴얼 미기재(N 추정). **실패 시 `-1`** |
| `get_external_torque()` | ✅ | 관절별 외력 토크 float[6] |
| `get_joint_torque()` | ✅ | 관절 센서 토크 float[6] |

### 2.3 힘 · 순응 제어 (닿음 감지 놓기, 밀어 넣기)

| 함수 | ROS 2 | 요점 |
|---|---|---|
| `task_compliance_ctrl(stx=[3000,3000,3000,200,200,200], time=0)` | ✅ | 순응 제어 시작. `time` 0~1.0 s |
| `set_stiffnessx(stx=[500,500,500,100,100,100], time=0)` | ✅ | 강성 변경. M 시리즈 범위: 병진 0~20000 N/m, 회전 0~1000 Nm/rad |
| `set_desired_force(fd, dir, time=0, mod=DR_FC_MOD_ABS)` | ✅ | `fd` 목표 힘(예제상 N), `dir` 1 = 힘 제어 / 0 = 순응. `mod` ABS(0) 또는 REL(1) |
| `check_force_condition(axis, min, max, ref)` | ✅ | 힘 크기 조건. **ROS 2: 만족 0 / 불만족 -1.** `DR_AXIS_X/Y/Z`(힘), `A/B/C`(모멘트, ref가 강제로 `DR_TOOL`). min·max 둘 다 생략하면 오류 |
| `check_position_condition(axis, min, max, ref, mod, pos)` | ✅ | 위치 조건. X/Y/Z만. ROS 2 반환값 형식은 사용 전 확인 |
| `release_force(time=0)` | ✅ | 목표 힘을 0으로 줄이고 순응 제어로 복귀 |
| `release_compliance_ctrl()` | ✅ | 순응 제어 종료, 현재 위치에서 위치 제어 시작 |

기본 흐름 (Base 기준 -Z 방향으로 누르다가 닿으면 해제). **ROS 2 반환값(만족 = 0)에 맞춘 형태**다:

```python
CONDITION_MET = 0   # DSR_ROBOT2: 조건 만족 0, 불만족·실패 -1 (DRL True/False와 반대)

set_ref_coord(DR_BASE)
task_compliance_ctrl(stx=[3000, 3000, 3000, 200, 200, 200])
try:
    set_desired_force(fd=[0, 0, -FORCE_N, 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
    deadline = time.monotonic() + CONTACT_TIMEOUT_S
    # 닿음 = 힘의 크기가 CONTACT_N 이상 → min을 쓴다 (max가 아님)
    while check_force_condition(DR_AXIS_Z, min=CONTACT_N, ref=DR_BASE) != CONDITION_MET:
        if time.monotonic() > deadline:
            raise TimeoutError('contact not detected')
finally:
    release_force()
    release_compliance_ctrl()   # 예외가 나도 반드시 해제
```

- `FORCE_N`, `CONTACT_N`, `CONTACT_TIMEOUT_S` 값은 **실제 로봇에서 저속으로 검증**해야 한다.
- `-1`은 "아직 안 닿음"과 "서비스 실패"를 구분하지 못한다. 필요하면 `get_tool_force(DR_BASE)` 값으로 보조 확인한다.
- 매뉴얼 원문 예제의 while 블록은 웹 추출 중 들여쓰기가 깨져 있어 원문을 다시 확인할 것.

### 2.4 정지 · IO

| 함수 | ROS 2 | 요점 |
|---|---|---|
| `stop(st_mode)` | ❌ (DRL 전용) | 매뉴얼: 모션만 정지, 프로그램은 계속 실행 |
| `drl_script_stop(stop_mode)` | ✅ | DRL 스크립트 정지용. 모션 정지에는 아래 서비스 사용 |
| 서비스 `/<robot_id>/motion/move_stop` (`dsr_msgs2/srv/MoveStop`) | ✅ (래퍼 없음) | `stop_mode`: `DR_QSTOP_STO=0`, `DR_QSTOP=1`, `DR_SSTOP=2`, `DR_HOLD=3` → `success` 반환. 협동1이 이 방식 사용 |
| `set_digital_output(index, val=None)` | ✅ | 컨트롤러 디지털 출력 1~16. 음수 index = OFF |

정지 모드 의미 (매뉴얼): `DR_QSTOP_STO` 최대 감속 후 정지(Cat.1), `DR_QSTOP` 최대 감속(Cat.2), `DR_SSTOP` 최대 감속 시간의 약 1.5배로 부드럽게 정지, `DR_HOLD` 감속 없이 즉시 정지.

---

## 3. 아직 확인하지 않은 것

- `move_stop` 서비스의 실제 정지 동작 (에뮬레이터에서 먼저 확인)
- `check_position_condition`, `task_compliance_ctrl` 등의 ROS 2 반환값 형식 (0/-1인지)
- 힘 단위(N) — 매뉴얼 예제 주석 기준 추정
- RG2 제어: 두산 API가 아니라 OnRobot 쪽(Modbus TCP, `onrobot-ros2` 패키지)이므로 별도 정리 필요
- 블렌딩(`radius`), 사용자 좌표계(`set_user_cart_coord`)는 필요해지면 확인
