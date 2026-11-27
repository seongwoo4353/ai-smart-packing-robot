# integration_mock (통합 테스트용 가짜 노드)

> 통합 파트 2026-11-27 (HT). 로봇 · 카메라 · MongoDB 없이 **음성 → 계획 → 제어 → DB** 흐름을 확인합니다.
> 실제 노드(`perception`, `db_server`, `robot_control`)가 생기면 그 노드를 대신 띄우면 됩니다. 이름 · 타입이 같습니다.

| 노드 | 대신하는 것 | 제공 |
|---|---|---|
| `mock_perception` | 인지 | `/perception/objects`, `/perception/check`, `/perception/inventory`(latched) |
| `mock_db` | DB (`db_server`) | `/db/order` 구독, `/ontology/query`, `/db/box`, `/db/save_instances`, `/db/save_run` → JSON 파일 저장 |
| `mock_control` | 제어 (`/pack` Action Server) | 물건마다 grasp → place 피드백, 시험용 실패(`fail_at`) |
| `fake_order` | 음성 노드 (마이크 · LLM 없이) | `/order` + `/db/order` 발행, `/alert` 받아서 출력 |

가짜 데이터: `config/mock_seed.json` (물건 4종, 상자 `"1"` · `"2"` · `"2-1"` 내부 실측, 선반 위 물건 5개)

## 빌드 (사람이 직접)
```bash
cd ws
colcon build --packages-select packing_interfaces voice_processing packing_planner integration_mock
source install/setup.bash
```

## 실행
```bash
# 터미널 1: 가짜 인지 · DB · 제어 + 진짜 계획 노드
ros2 launch integration_mock mock_all.launch.py

# 터미널 2: 주문 보내기
ros2 run integration_mock fake_order --text "상자 1호에 마이쮸 두 개 넣어 줘" --items 마이쮸:2   # 1호에 적재 성공
ros2 run integration_mock fake_order --text "상자 1호에 오레오 하나" --items 오레오:1            # /alert box_too_small
ros2 run integration_mock fake_order --items 빼빼로:1                                           # /alert box_not_selected
ros2 run integration_mock fake_order --text "대 상자에 적재 진행해 줘"                          # 선반 위 전부 → 2-1호

# 부분 재계획 시험: 2번째 물건 잡기 실패 (한 번만)
ros2 launch integration_mock mock_all.launch.py fail_at:=2 fail_reason:=GRASP_FAILED
```
- 진짜 음성 노드를 쓰려면 터미널 2 대신 `ros2 run voice_processing voice_order` 후 "헬로 로키" → "상자 1호에 적재해 줘"
- UI: `ros2 run ui web_ui` → 알림 칸에 "더 큰 상자로 바꾸세요"가 뜨는지 확인
- 저장 결과: `~/.ros/integration_mock_db/Order.json`, `PackingResult.json`, `ProductInstance.json`

## ROS 없이 테스트
```bash
cd ws/src/integration_mock && python3 -m pytest test/ -q
```

## 가짜라서 실제와 다른 점
- 인식 위치는 고정값 (선반 좌표계 `shelf`, z = 0). 카메라 → 선반 TF 변환은 없음
- 제어는 로봇을 움직이지 않음. 좌표 범위 · 역기구학 검사 없음
- DB는 JSON 파일. 이미지 경로 · 로그는 저장하지 않음
