# yolo_phase2_muzoko: Phase 2 전체 동작 가상 시뮬레이션 (2026-12-01)

**음성 → YOLO v11 · CV → 강화학습 계획 → 확인 → 제어 → MuJoCo 로봇이 집어 적재 → CV 확인**을 실제 로봇 없이 돌립니다.
제어 · 인지 · 계획 · 음성 · UI 코드는 `yolo_test_modification` 것을 쓰고, **로봇 · RG2 · RealSense 만** `mujoco_sim` 이 대신합니다.
통신은 이 컴퓨터 안(ROS_DOMAIN_ID 61)에서만 하고 실제 로봇 주소에는 연결하지 않습니다.

## 1. 처음 한 번
```bash
bash yolo_phase2_muzoko.sh setup
```
```bash
bash yolo_phase2_muzoko.sh build
```
```bash
bash yolo_phase2_muzoko.sh doctor
```
필요한 것: ROS 2 Jazzy, `~/cobot2_ws`(두산 메시지 `dsr_msgs2`), MuJoCo 파이썬(`~/mujoco_ws/.venv`, 없으면 setup 이 `.sim-venv` 를 만듦).

## 2. 실행

| | 터미널 1 | 터미널 2 |
|---|---|---|
| ① 문장으로 주문 | `bash yolo_phase2_muzoko.sh sim` | `bash yolo_phase2_muzoko.sh say "오레오 하나랑 마이쮸 하나 포장해 줘"` → 팝업 [네] |
| ② 마이크 음성 | `VOICE=on bash yolo_phase2_muzoko.sh sim` | `bash yolo_phase2_muzoko.sh voice` → 말하기 → [네] |
| ③ 강화학습 자동 10 에포크 | `SPEED=4.0 bash yolo_phase2_muzoko.sh rl` | `bash yolo_phase2_muzoko.sh loop` |
| ④ **페이즈 2 상품** | `CV=truth ITEMS=P004:1,P005:1 bash yolo_phase2_muzoko.sh sim` | `bash yolo_phase2_muzoko.sh order 다이제:1 초코송이:1` |
| ⑤ 최선 배치 비교 | `bash yolo_phase2_muzoko.sh rl-best` | `EVAL=before bash yolo_phase2_muzoko.sh loop` |

- 물건 다시 놓기: `bash yolo_phase2_muzoko.sh put 다이제:1 마이쮸:1` (상자도 비움). 상자는 계획이 고르면 자동으로 놓입니다.
- 창 없이: `VIEW=false`. 3D 창을 닫아도 시뮬레이션은 계속됩니다.
- 음성(②)은 OpenAI 로 전송되고 마이크가 필요합니다. `say` 는 키가 없으면 간단한 규칙으로 해석합니다.
- 결과: `demo/runs/epochs/<주문>/`(계획 · 결과 그림), `loop_log.jsonl`(시뮬 정답과 CV 판정 비교 포함), `demo/runs/camera/`

## 3. YOLO v11 (`models/best.pt`, 2026-12-02 교체. 이전 v10 은 `models/best_v10.pt`, v9 는 `models/best_v9.pt`)

받은 파일은 **구조 YOLOv8n-seg, 8종**(다이제 · 오레오 · 초코비 · 초코픽 · 초코송이 · 마이쮸 · 빼빼로 · 파이)입니다. YOLOv9 · v10 구조가 아니라 9 · 10번째 학습 모델입니다. v11 sha256 앞 16자 `a73733726da236b8` (packing-products-13 데이터, 50 epoch, 클래스는 v9 · v10 과 같은 8종).

| 상품 (시뮬 영상, 위에서 봄) | 결과 |
|---|---|
| 오레오 · 마이쮸 · 빼빼로 | 잘 찾음. 루프 4번에서 모두 성공 |
| 다이제 | 0.95 / 0.56 |
| 초코송이 | 0.33 ~ 0.50 (기준 0.6 미달) |
| **초코비** | **빼빼로로 오인** (0.98, 0.81) |
| **초코픽** | **마이쮸로 오인** (0.95, 0.56) |

2장씩 본 값이고 시뮬 그림이라 실물과 다를 수 있습니다. 그래서 페이즈 2 상품은 `CV=truth`(시뮬 정답)로 나머지 과정을 시험합니다. **이때 YOLO 는 시험되지 않습니다.**

## 4. 확인한 것 (빌드하지 않고 소스로 실행, 로봇 없음)

| | 결과 |
|---|---|
| YOLO v9 + 전체 과정 | 단품 · 2개 · 3개 주문 5번 모두 적재, CV 판정 = 시뮬 정답 |
| 자동 강화학습 루프 (YOLO v9) | 4 에포크 성공, 갱신 1회까지 |
| 페이즈 2 상품 (`CV=truth`) | 7종 모두 적재 성공. 빼빼로 + 오레오 + 마이쮸 3개도 성공 |
| 상자 위 자동 촬영 · 평평함 · 격자 | 동작 |
| 마찰만으로 쥐기 (`GRASP=friction`) | 오레오 · 마이쮸 적재됨 |
| 시험 | `mujoco_sim` 8, 인지 23, 로봇 루프 10 통과. 계획 377 통과 · 3 실패(아래) |

**확인하지 못한 것**: `setup` · `build` · `sim` 명령(launch 로 한꺼번에 켜기), 마이크 음성, OpenAI 해석.

## 5. 시뮬에서 알게 된 것
- **키 큰 물건(다이제 · 초코비 · 초코픽)** 은 2호 상자 먼 자리에서 팔 높이 한도에 걸립니다(실제 제어에도 같은 한도). 이 폴더의 강화학습 계획은 가까운 자리만 고르게 했습니다(`phase2_plan.py tall_ok`). **기존 알고리즘은 모릅니다**: 강화학습이 자리를 못 찾아 넘어가면 `OUT_OF_REACH` 로 실패합니다. 초코픽 + 빼빼로, 다이제 + 초코픽 조합에서 자주 그렇습니다.
- 상자 격자 비교(IoU)는 제대로 놓여도 0.62 ~ 0.75 입니다(2번). 벽 · 옆면이 칸으로 잡히는 것으로 보입니다. `CVSCORE=apply` 로 점수에 넣기 전에 고쳐야 합니다.

## 6. 실물과 다른 점
- `GRASP=assist`(기본): **두 손가락이 물건에 닿았을 때만** 물건을 그리퍼에 고정합니다. 미끄러짐 · 찌그러짐은 나오지 않습니다.
- 물건은 단단한 물체이고 무게(P004 ~ P007)는 가정입니다. 조명 · 배경도 다릅니다. 집기 성공률을 실물 값으로 보면 안 됩니다.
- 닫은 폭을 정확히 알아 빈손이면 바로 `GRASP_FAILED` 입니다. 힘 센서는 0 입니다. 밀기는 지원하지 않습니다.
- 속도는 `SPEED` 배(기본 2)입니다. 자동 루프는 [네] 를 대신 누릅니다(**실제 로봇 폴더에는 없는 기능**).
- 초코픽(원뿔대)은 계획에서 지름 65 원기둥으로 봅니다. 상품 이름을 실제 DB · YOLO 이름(Diget …)으로 바꿔 시드 시험 3개가 실패합니다(예상한 것).

## 7. 바꾼 파일 (`yolo_test_modification` 대비)

| 파일 | 내용 |
|---|---|
| `ws/src/mujoco_sim/` (새) | 장면 · 로봇 · 카메라 · `/pack` · 두산 서비스 · 정답 인식 |
| `cobot2_bringup` | `robot:=mujoco` 와 시뮬 인자 |
| `packing_planner` | `tall_ok`, 시도 횟수, 상품 이름 · 클래스 |
| `perception` · `voice_processing` | 페이즈 2 상품 이름 |
| `demo/test/yolo_final_loop.py` · `say.py` | 자동 루프 · 문장 주문 |

에셋: `~/mujoco_ws/mujoco_project` 의 `cobot2_sim/assets` (라이선스 `ws/src/mujoco_sim/assets/licenses`).
"내리기" 단계: 가상 학습(자리만)에서는 삭제, 로봇(시뮬 포함) 갱신에는 유지.
