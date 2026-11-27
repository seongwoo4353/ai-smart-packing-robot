# system_check: 시스템 점검 노드 + 웹 UI 사용자 · 개발자 모드

`system_check` 노드가 자동 점검과 사람 확인 상태를 `/system/health`(JSON)로 내보내고, `ui` 패키지의 웹 UI가 그것을 보여 준다.
형식: `docs/인터페이스.md` "시스템 점검".

## 한 번에 띄우기 (통합 launch, 추천)
```bash
cd ws && colcon build --packages-select system_check ui manual_control cobot2_bringup voice_processing
source install/setup.bash
ros2 launch cobot2_bringup system.launch.py                    # 가짜 노드 + 점검 + 조작 + UI
ros2 launch cobot2_bringup system.launch.py mode:=real dev_pin:=1234   # 실제 (로봇 · 카메라는 따로, 또는 robot:=true camera:=true)
```
조작 명령: 음성 "멈춰" · "홈으로" · "직접 교시" · "취소" 또는 개발자 모드 버튼 → `/voice/command` → `manual_control`

## 빌드 (사람이 직접)
```bash
cd ws
colcon build --packages-select system_check ui
source install/setup.bash
```

## 실행
```bash
# 실제 로봇 · 카메라 · 음성
ros2 launch system_check system_check.launch.py
UI_DEV_PIN=1234 ros2 run ui web_ui            # http://localhost:8000  (개발자 모드: 주소 끝에 #dev)

# 가짜 노드 시험 (로봇 · 카메라 · 마이크가 없어도 ready 가 되는 profile)
ros2 launch integration_mock mock_all.launch.py
ros2 launch system_check system_check.launch.py profile:=mock
ros2 run ui web_ui
```
- `UI_DEV_PIN` 이 없으면 개발자 모드가 PIN 없이 열리고 화면에 경고가 뜬다
- `ros2 run ui web_ui --no-gate`: 점검과 상관없이 주문 시작 허용 (예전 동작)

## 점검 항목 (`config/real.yaml` · `config/mock.yaml`)
| key | 보는 것 | real 필수 | mock 필수 |
|---|---|---|---|
| `robot` | `/dsr01/dsr_controller2/...` 서비스 서버가 있는지 | O | |
| `camera` | 컬러 토픽 주기 ≥ `camera.min_hz`, 깊이 토픽, camera_info 해상도 | O | |
| `joint_states` | `/dsr01/joint_states` 주기 ≥ `joint_states.min_hz` | O | |
| `db` | `/db/box` · `/ontology/dict` · `/db/save_run` 서비스 서버 | O | O |
| `planner` | `planner` 노드 | O | O |
| `voice` | `/voice/order` 서비스 서버 | O | |
| `llm` | `OPENAI_API_KEY` 가 환경변수나 `voice_processing/resource/.env` 에 있는지 (값은 보내지 않음) | O | |
| `mic` | 입력 장치가 있는지 (USB 장치가 없으면 주의) | O | |

- 필수(`required_checks`) 항목이 실패하면 `error` → `ready` 아님. 필수가 아닌 항목의 실패는 `warn`
- 파라미터는 매 주기 다시 읽는다 → 개발자 모드 "노드 파라미터"나 `ros2 param set /system_check required_checks "[db, planner]"` 로 바로 바뀐다 (노드를 다시 켜면 yaml 값으로 돌아감)
- 사람 확인(작업 공간 · 비상정지 · 물건)은 적재 Action 이 끝나거나 새 `error` 가 생기면 풀린다

## 웹 UI
- **사용자 모드**: 상태 표시줄, 준비 상태(안 되는 이유), 오늘 대시보드(주문 · 완료 · 실패 · 마지막 상자), 음성 주문(준비 안 되면 버튼 막힘), 응답 · 주문 · 기록
- **개발자 모드** (PIN): 점검 상세 + 고치는 방법, 사람 확인 체크, 점검 무시, 멈춤(`/voice/command stop` + 로봇 `move_stop`), 그래프(토픽 Hz · CPU · 메모리, 최근 5분, 표로 보기), 노드 상태, 노드 파라미터 보기 · 바꾸기, 시스템 이벤트, 테스트용 선반 수량
- 홈 · 직접 교시 버튼은 제어 파트와 통신을 정한 뒤 연결 (지금은 비활성)

## 테스트 (ROS 없이 판정 로직만)
```bash
python3 -m pytest ws/src/system_check/test ws/src/ui/test
```
