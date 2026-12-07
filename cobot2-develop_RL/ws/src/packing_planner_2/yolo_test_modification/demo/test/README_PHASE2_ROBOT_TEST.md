# Phase 2 두산 RGB-D·마이크·PPO 통합 테스트

ZIP 안의 `test/`를 Ubuntu의 `~/Downloads/cobot2_phase2_4kdia_planning/`에 풀면
`test/phase2_robot_test.py`가 생긴다. ROS2 명령은 Phase 2 패치를 적용하고 빌드한
**전체 cobot2 워크스페이스**를 사용한다. 기존 Phase 2 ZIP에는 전체 ROS2 bringup과 제어 패키지가
들어 있지 않다. 실제 카메라 캘리브레이션과 두산 현재 TCP 조회 서비스가 동작해야 한다.

## 카메라 및 마이크 입력

두산 암을 관찰 자세에 정지시킨 뒤 기존 RealSense 드라이버와 현재 TCP 읽기 서비스를
사용한다. 아래 인지 노드는 카메라 획득 시 로봇 관찰 자세 이동을 호출하지 않는다.
모델을 만든 측의 실제 Python 추론 로더를 `TRANSFORMER_FACTORY`에 설정한다.
현재 RGB-D 파이프라인은 원본 프레임의 인스턴스 마스크가 필요하다.

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/cobot2/ws/install/setup.bash
export TRANSFORMER_CHECKPOINT="$HOME/Downloads/checkpoint_best_total.pth"
# 실제 추론 모듈과 함수 이름으로 지정한다.
export TRANSFORMER_FACTORY='your_module:load_detector'
ros2 run perception perception_node --ros-args \
  -p observe:=false \
  -p model_path:="$TRANSFORMER_CHECKPOINT" \
  -p detector_factory:="$TRANSFORMER_FACTORY"
```

마이크를 사용할 때는 `/order`나 `/voice/command`에 제어 구독자가 없는 별도 테스트
그래프에서 음성 노드를 시작한다. 기존 음성 노드는 음성을 OpenAI STT에 전송하므로 해당
입력 경로를 사용할 때만 시작한다. 기존 음성 노드의 API 키·마이크 장치 설정을 그대로 사용한다.

```bash
ros2 run voice_processing voice_order --ros-args -p auto_listen:=false
```

아래에서는 `COBOT2_WS`를 실제 빌드한 cobot2의 `ws` 절대 경로로 설정하고, Phase 2 ZIP을 푼
폴더에서 실행한다. 마이크 없이 카메라에 보인 모든 상품을 수집하려면 `--microphone`을 빼고,
텍스트 주문을 쓰려면 `--order order.json`으로 바꾼다.

```bash
P="$COBOT2_WS/src/packing_planner"
python3 test/phase2_robot_test.py capture --microphone \
  --mongo-seed "$P/config/mongo_seed.json" \
  --ontology-seed "$P/config/ontology_seed.json" \
  --capture-output runs/capture-01.json --output runs/orders-01.jsonl

python3 test/phase2_robot_test.py train \
  --orders runs/orders-01.jsonl --output runs/training
```

학습은 수집한 주문과 치수·형상·무게를 이용해 상자 안에서 가상 배치를 수행한다.
학습과 마이크 명령 사이에 실제 로봇 반복 구동은 없다. 실제 상품 주문으로 성능을 측정하려면
서로 다른 주문을 여러 번 수집하고 검증 주문은 `--eval-orders`에 별도로 지정한다.

## PPO 계획과 두산 제어 점검

기존 ROS2 플래너를 `planner.mode=ppo`와 `planner.ppo_checkpoint=<절대경로>/ppo_5mm.pt`로
실행한다. 실제 로봇과 분리된 그래프에서 잡을 상품의 위치가 들어 있는 인지 노드와
해당 플래너를 실행하고 주문을 발행한다. 예제의 P001은 현장에 보이는 상품 ID로 바꾼다.
마이크 수집을 마친 뒤 진행하는 단계다.

```bash
ros2 run packing_planner planner --ros-args \
  --params-file "$COBOT2_WS/src/packing_planner/config/planner.yaml" \
  -p db.source:=seed -p planner.mode:=ppo \
  -p planner.ppo_checkpoint:="$PWD/runs/training/ppo_5mm.pt"
```

다른 터미널에서 같은 ROS 도메인과 워크스페이스를 사용한다.

```bash
order='{"order_id":"PHASE2-CONTROL-01","items":[{"product_id":"P001","quantity":1}]}'
ros2 topic pub --once /order std_msgs/msg/String "data: '$order'"
```

다음 명령으로 해당 주문의 `/plan/preview`를 기록한다.

```bash
python3 test/phase2_robot_test.py preview \
  --order-id PHASE2-CONTROL-01 --output runs/plan.json
python3 test/phase2_robot_test.py control-check \
  --plan runs/plan.json --robot-config "$COBOT2_WS/src/robot_control/config/robot.yaml" \
  --output runs/control-result.json
```

`control-check`는 프로젝트의 `plan_goal()`과 `GoalRunner`를 로컬 dry-run으로 호출한다.
상자 기준 좌표 변환, 제어의 파지·배치 단계 생성, 기존 검증 결과를 기록하며 계획 거절 시
종료 코드 1을 반환한다. PPO 실행 방지는 유지한다. 이 테스트는 실제 로봇 명령을 보내지
않으며 전체 로봇 링크의 경로 시뮬레이션 또는 실제 안전 검증을 대체하지 않는다.

## 환경에서 검증한 범위

데이터 변환 단위 테스트와 CPU 학습 명령을 검증했다. 첨부 체크포인트는 실행 환경의
32 MiB 전송 한도를 초과했고, 이 환경에는 ROS2와 실물 장비가 없어 실물 검출·음성·제어는 미검증이다.

기존 제어 테스트는 25개 통과, 1개 실패했다. 실패한 테스트는 빼빼로 파지 폭의
계획값 85 mm와 제어 설정값 89 mm 차이 등으로 경고가 발생하는데 경고가 없다고 기대한다.
실물 시험 전에 사용 중인 로봇 설정과 상품 규격을 대조한다.
