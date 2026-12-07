# 적재 강화학습 패키지

기존 플래너와 함께 설치한다. 학습은 ROS2와 실제 로봇 없이 CPU에서 실행한다.

```sh
cd ws/src/packing_planner
python -m pip install -r phase2-requirements.txt
PYTHONPATH=. python -m packing_planner.phase2_cli --output /tmp/cobot2-phase2
```

별도 주문 데이터가 있으면 `--train-orders train.jsonl --eval-orders held_out.jsonl`을 사용한다. 파일을 지정하지 않은 단계는 재현 가능한 합성 주문으로 실행한다. 학습만 실행하려면 `--train-only`를 붙인다. 주문마다 한 줄에 다음 구조를 사용한다.

```json
{"items":[{"instance_id":"A-1","product_id":"A","dims_mm":[40,35,45],"shape":"box","weight_g":180},{"instance_id":"B-1","product_id":"B","dims_mm":[35,35,50],"shape":"cylinder","weight_g":90}]}
```

형상은 `box`, `cylinder`, `hex_prism`을 지원한다. 길이 단위는 mm이고 무게는 g이다. 가중치는 J1부터 0.30, 0.20, 0.10, 0.40이다. 10mm→5mm 커리큘럼 양쪽에서 보상 칸은 5mm다. 로그의 `value_loss`는 Critic 평균제곱오차이며, 0.5 이하이면 해당 단계를 종료한다.

완성 배치의 관측 점수는 `rollout(..., terminal_reward=...)`로 연결할 수 있다. 기록된 흔들기 전후 포즈는 `python -m packing_planner.phase2_cv_reward trial.json`으로 채점한다. 입출력 키는 `phase2_cv_reward.score_trial`을 참고한다. 기본 훈련 CLI는 카메라 관측을 생성하지 않는다.

ROS2에서 `planner.mode=ppo`와 `planner.ppo_checkpoint`를 지정하면 미리보기까지 실행한다. 검출 모델은 기존 학습 코드의 아키텍처와 클래스 매핑을 확인한 후, `model_path:=/path/checkpoint_best_total.pth detector_factory:=module:function`에 연결한다. `function(Path)`은 `(bgr_image, min_confidence)`를 받는 호출 가능 객체를 반환한다. 검출 레코드는 기존 `camera_scan.Detection`이며, 원본 이미지 크기의 인스턴스 마스크가 있어야 RGB-D 추정을 진행할 수 있다. 모델 가중치와 로봇 실행은 이 패키지에 포함되지 않는다.
