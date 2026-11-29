# integration_mock (통합 테스트용 가짜 노드)

> 통합 파트 2026-11-27 (HT). 로봇 · 카메라 · MongoDB 없이 **음성 → 계획 → 제어 → DB** 흐름을 확인합니다.
> 실제 노드(`perception`, `db_server`, `robot_control`)가 생기면 그 노드를 대신 띄우면 됩니다. 이름 · 타입이 같습니다.

| 노드 | 대신하는 것 | 제공 |
|---|---|---|
| `mock_perception` | 인지 | `/perception/objects`, `/perception/inventory`(latched) |
| `mock_db` | DB (`db_server`) | `/db/order` 구독, `/ontology/dict`(물성 딕셔너리 JSON), `/db/box`, `/db/save_instances`, `/db/save_run` → JSON 파일 저장 |
| `mock_control` | 제어 (`/pack` Action Server) | 물건마다 grasp → place 피드백, 시험용 실패(`fail_at`) |
| `fake_order` | 음성 노드 (마이크 · LLM 없이) | `/order` + `/db/order` 발행, `/alert` 받아서 출력 |

가짜 데이터: `config/mock_seed.json` (물건 4종, 상자 `B001` · `B002` · `B003` (1 : B001, 2 : B002, 3 : B003 = 1 · 2 · 2-1호) 내부 실측, 상품 `P001` ~ `P004`, 선반 위 물건 5개)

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
# 상자는 항상 다 들어가는 가장 작은 상자를 계획이 자동으로 고른다 (결정 2026-11-27). /alert box_selected 로 알림
ros2 run integration_mock fake_order --items 마이쮸:2                  # → 1호
ros2 run integration_mock fake_order --items 오레오:1                  # 오레오 220mm > 1호 211mm → 2호
ros2 run integration_mock fake_order --text "적재 진행해 줘"           # 선반 위 전부

# 부분 재계획 시험: 2번째 물건 잡기 실패 (한 번만)
ros2 launch integration_mock mock_all.launch.py fail_at:=2 fail_reason:=GRASP_FAILED
```
- 진짜 음성 노드를 쓰려면 터미널 2 대신 `ros2 run voice_processing voice_order` 후 "헬로 로키" → "마이쮸 두 개 넣어 줘"
- UI: `ros2 run ui web_ui` → 알림 칸에 "1호 상자를 사용합니다. 작업 위치에 놓아 주세요."가 뜨는지 확인 (상자 가져오기는 TODO)
- 물성: `ros2 service call /ontology/dict packing_interfaces/srv/OntologyDict "{keys: [pepero_almond]}"`
- 저장 결과: `~/.ros/integration_mock_db/Order.json`, `PackingResult.json`, `ProductInstance.json`

## ROS 없이 테스트
```bash
cd ws/src/integration_mock && python3 -m pytest test/ -q
```

## 가짜라서 실제와 다른 점
- 인식 위치는 고정값 (선반 좌표계 `shelf`, z = 0). 카메라 → 선반 TF 변환은 없음
- 제어는 로봇을 움직이지 않음. 좌표 범위 · 역기구학 검사 없음
- DB는 JSON 파일. 이미지 경로 · 로그는 저장하지 않음
