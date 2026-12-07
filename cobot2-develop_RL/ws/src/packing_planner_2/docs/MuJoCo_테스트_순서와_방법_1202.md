# MuJoCo 가상 시뮬레이션 강화학습: 테스트 순서와 방법 (2026-12-02, 4판)

> **4판에서 바뀐 점**: 다시 집기(C) · 못 잡으면 건너뛰기(D) · 눕힌 배치 후보(A) · 작업대 멈춤턱에서 밀어 눕히기(B) · 상자 안에서 밀어 눕히기(E). 자세한 내용은 9장.
> 코드가 바뀌어 **빌드 후 새 학습**으로 시작합니다 (코드 id 가 달라 이전 에피소드는 섞이지 않음). 조합 캐시는 배치 파일이 바뀌어 자동으로 다시 만듭니다.

가상 로봇(MuJoCo)에서 **인식 → 적재 계획(PPO) → 동작 제어 → CV 확인 → 점수 기록 → 정책 갱신**을 반복합니다.
실제 로봇은 움직이지 않습니다. 음성 주문으로 시작하려면 7장을 보세요.

## 0. 한눈에

```bash
cd ~/yolo_phase2_muzoko
bash yolo_phase2_muzoko.sh setup     # 처음 한 번 (설치)
bash yolo_phase2_muzoko.sh build     # 처음 한 번 + 코드를 바꾼 뒤
bash yolo_phase2_muzoko.sh doctor    # 준비 점검
TOTAL=800 bash yolo_phase2_muzoko.sh auto     # 혼자 800 에포크 (충전기 꽂기)
watch -n 30 bash yolo_phase2_muzoko.sh status  # 다른 터미널: 진행 · 평가 짝 비교
```

지난 학습(1차 v2 196 에포크 · 2차 v3 194 에포크)과 DB 는 `demo/runs/backup_1202/` 에 따로 저장했습니다. 결과 보고서: `demo/runs/report/강화학습_결과_v2_1202.html`

## 1. 준비 (처음 한 번)

| 무엇 | 확인 |
|---|---|
| Ubuntu 24.04 · ROS 2 Jazzy · 두산 패키지 `~/cobot2_ws` (빌드됨) | `ls ~/cobot2_ws/install/setup.bash` |
| MuJoCo 파이썬 | `~/mujoco_ws/.venv` (없으면 `setup`이 `.sim-venv`를 만듦) |
| YOLO 모델 | `models/best.pt` = **v11** (zip에 들어 있음, YOLOv8n-seg 8클래스, sha256 앞 16자 `a73733726da236b8`). 이전 v10 = `models/best_v10.pt`, v9 = `models/best_v9.pt` |
| DB 접속 파일 | `~/cobot2/db/.env` (zip에는 없음, **커밋·공유 금지**). 없으면 `RLDB=off`로 돌리면 이 컴퓨터에만 남김 |
| 노트북 | **충전기 연결.** 배터리면 15분 무입력에 절전합니다 (12-01 밤에 3번 멈춤). `auto`가 GNOME 절전을 막지만 충전기가 가장 확실합니다 |

```bash
unzip ~/다운로드/yolo_phase2_muzoko.zip -d ~      # 이미 있으면 다른 곳에 풀거나 기존 폴더를 옮긴 뒤
cd ~/yolo_phase2_muzoko
bash yolo_phase2_muzoko.sh setup
bash yolo_phase2_muzoko.sh build
bash yolo_phase2_muzoko.sh doctor
```

## 2. 시험 (로봇 · 시뮬 없이, 1~2분)

```bash
cd ~/yolo_phase2_muzoko/ws/src/packing_planner && ../../../.phase2-venv/bin/python -m pytest -q test/test_phase2_update.py
cd ~/yolo_phase2_muzoko/ws/src/mujoco_sim && ~/mujoco_ws/.venv/bin/python -m pytest -q test
cd ~/yolo_phase2_muzoko && bash -c 'source /opt/ros/jazzy/setup.bash; source ~/cobot2_ws/install/setup.bash; source ws/install/setup.bash; cd demo/test && ../../.phase2-venv/bin/python -m pytest -q test_rl_loop.py'
```

12-02 (3판) 결과: planner 30 · 시뮬 21 · 루프 32 · 음성 37 · 제어 156 통과 (제어 1개 실패는 원래 있던 쥐는 폭 경고 테스트).

## 3. 눈으로 한 번 보기 (선택)

```bash
bash yolo_phase2_muzoko.sh rl          # 터미널 1: MuJoCo 창 + 웹 화면 (http://localhost:8000)
EPOCHS=2 bash yolo_phase2_muzoko.sh loop   # 터미널 2: 2 에포크만
```

- MuJoCo 창은 **닫지 마세요** (닫으면 GNOME이 프로그램을 강제 종료). 창 없이 하려면 `VIEW=false`.
- 끝내기: 각 터미널에서 Ctrl+C.

## 4. 본 학습: `auto`

```bash
cd ~/yolo_phase2_muzoko && TOTAL=800 bash yolo_phase2_muzoko.sh auto
```

- 시뮬 켜기 → 학습 → 노드가 꺼지면 다시 켜기를 반복합니다. Ctrl+C로 멈추고, 같은 명령으로 이어서 합니다.
- **새로 시작**: 지난 기록을 옮기고 자동 상태 파일을 지운 뒤 실행합니다 (안 지우면 지난 목표로 이어짐).
  ```bash
  cd ~/yolo_phase2_muzoko/demo/runs && mv loop_log.jsonl loop_log_$(date +%m%d_%H%M).jsonl; mv eval_log.jsonl eval_log_$(date +%m%d_%H%M).jsonl; rm -f auto_goal auto_faults auto_faults_runs auto_note.txt
  ```
- 시작 점검(`doctor`)이 코드 · 설정 파일이 빌드와 다르면 멈춥니다 → `build` 후 다시.
- `UNTIL=08:00`이면 그 시각에 멈춥니다 (안내도 `auto_loop.log`에 남음).
- 다른 터미널에서 DB가 쌓이는지 보기:
  ```bash
  watch -n 10 /usr/bin/python3 ~/yolo_phase2_muzoko/demo/test/rl_db.py check
  ```

### 기본 설정 (바꾸려면 앞에 붙임)

| 설정 | 기본 | 뜻 |
|---|---|---|
| `PRODUCTS` | `all` | Phase 2 상품 7종 |
| `MIN_ITEMS` · `MAX_ITEMS` · `MAX_EACH` | 2 · 5 · 1 | 한 주문의 물건 수, 같은 상품 최대 개수 (DB 상품 7종이 각 1개씩). 작업대에 놓이는 것만 → **75가지** (다 담음 51 + 상자에 다 안 들어가 일부만 담음 24, 학습 60 · 평가 15). `강화학습_조합_1202.md` |
| `SIM_FAULTS` | (자동) | 안 주면 **off 로 시작** → 최근 40 에포크 성공률 70% **두 번 연속** + 엔트로피 1.0 이상이면 real (그 순간 새 기준 평가). 300 에포크가 지나도 꺼져 있으면 알림만 (`auto_note.txt`). 직접 주면 그 값 (`off` · `real` · `hard`) |
| `EPOCHS` | 10 | 갱신 간격 (에포크). 20 이면 갱신 한 번이 더 안정적이지만 느림 |
| `EVAL_EVERY` · `EVAL_EPOCHS` | 200 · (평가 조합 수 15) | 시작 · 200 에포크마다 · 마지막에 평가. 조합마다 한 번, 장면 씨앗은 조합 번호로 고정, 점수가 안 나오면 같은 장면으로 한 번 더, 집기 도움 끔. 설정(인식 · 고장 · 집기 도움 · 간격)을 기록하고 같은 설정끼리 **짝 비교 (평균 차이 ± 2×오차)** |
| `CVSCORE` | `apply` | CV 결과(바닥 칸 · 평평 · 계획과 비교)를 점수에 반영. `record`면 기록만 |
| `CV_AUTO` | `truth` | 인식: 시뮬 정답 (v9는 초코비 · 초코픽 · 초코송이를 헷갈렸음). **YOLO v11으로: `CV_AUTO=yolo`** (`CV=yolo`는 `rl`·`sim`을 켤 때) |
| `GRASP` | `friction` | 마찰로만 쥠 (놓침이 나옴) |
| `SIM_PICK_ASSIST` | 학습 `on` · 평가 `off` | 집는 동안(내려가기 · 쥐기 · 들기) 옆 물건과 그리퍼가 안 닿음. 정책과 무관한 집기 실패를 줄임. 실제 로봇엔 없음 |
| `SPEED_AUTO` · `VIEW_AUTO` | 8.0 · false | 시뮬 속도 · 창 |
| `RLDB` | (켜짐) | `off`면 DB에 안 씀 |
| `PPO_LYING` | `on` | 눕힌 배치(x · y 축이 위)도 PPO 후보로 냄. `off`면 세운 배치만 (3판과 같음) |

## 5. 점수와 학습 (v3, `phase2_reward.py`)

| 항목 | 점수 |
|---|---|
| 큰 물건부터 / 어김 | +5 / −5 |
| CV로 본 평평 / 아님 | +5 / −5 |
| 상자 맨 밑 30 mm 칸 1칸 채움 / 빔 | +1 / −1 (CV 5 mm 격자 36칸 = 1점) |
| 담김 (기본) | +10 |
| J4 (감싸는 부피 증가) | 최대 −2 |
| 다 담음 | (+2 + 5 × 기준 대비 개선 − 5 × (1 − 계획과 겹침)) ÷ 담은 수, 물건마다 |
| 집기: 못 잡음 · 놓침 · 찌부러짐 | −15 · −10 · −5 |
| 놓은 뒤 인식 실패 / 작업 멈춤 | −5 / −5, 3회 · 2회면 강제 종료 −10 |
| 걸림 | 1초당 −1 |
| 상자에 안 들어가 못 담은 물건 | 1개당 −5 (마지막 선택에, 다 못 담으면 완료 보너스 없음) |

- 실패한 물건 ≤ −5 < 0 ≤ 성공한 물건.
- **CV 바닥 칸**: 상자 쪽 관찰 자세에서 찍은 깊이 → 5 mm 격자 → 높이 8 mm 초과 · 상자 벽 1칸 제외 · 3×3 열기로 센 칸 (계획과 겹침 0.91).
- **외부 원인 실패**: 점수는 그대로 남기고, 학습에는 가중치 w만큼만 반영합니다 (주입한 멈춤 · IK · 사람 정지 0, 못 잡음 0.5, 놓침 · 찌부러짐 0.3). 확률을 강제로 내리는 장치에는 넣지 않습니다.
- **외부 원인 실패가 상자에 가기 전**(못 잡음 · 놓침 · 넘어뜨림 · 집는 중 멈춤)이면 그 선택은 **순서만** 배우고 자리는 배우지 않습니다. 놓는 중이었으면 자리도 배웁니다. 가치망은 늘 배웁니다.
- 시뮬은 실패 종류를 정답으로 판정합니다 (제자리 = 못 잡음, 기울거나 누움 = 넘어뜨림, 옮겨짐 = 놓침, 상자 안인데 CV 가 못 봄 = 인식 탓 0).
- PPO: 학습률 5e-4 · 반복 6 · KL 0.03, 엔트로피 0.02 → 0.005 (이 점수 규칙으로 한 갱신 10 → 30번), 지난 기록 40 에포크 (같은 점수 버전 · **같은 코드 번호**만). 코드 번호 = 점수 · PPO · 계획 · 갱신 · 제어 동작 · 시뮬 파일 내용 (주석 제외).
- 점수 버전 `item_v3`: 첫 갱신에서 가치망을 새로 시작합니다.

## 6. 결과 보기

| 무엇 | 어디 |
|---|---|
| 에포크 기록 | `demo/runs/loop_log.jsonl`, DB `RLEpisode` |
| 갱신 기록 · 모델 | `demo/runs/update_log.jsonl`, DB `RLUpdate` (정책 탓 · 외부 실패율, 놓기 점수, 엔트로피) |
| 평가 | `demo/runs/eval_log.jsonl` |
| 계획 · 실제 · 비교 그림 | `demo/runs/epochs/<주문>/plan.png · final.png · compare.png` |
| 실행 로그 | `demo/runs/auto_loop.log`, `auto_server.log` |
| 정책 모델 | `demo/runs/training/ppo_5mm.pt` |
| develop_RL 폴더에도 | `~/cobot2_rl/ws/src/packing_planner_2/results/mujoco_rl/` (에포크마다 복사) |
| 진행 요약 | `bash yolo_phase2_muzoko.sh status` (같은 코드 번호만, `--all` 전체): 다 담음 · 첫 물건 키 큰 것 성공률 · 넘어뜨림 · 끝난 이유 · 갱신 지표 · 평가 짝 비교 |
| 지난 학습 백업 | `demo/runs/backup_1202/` (DB 450 · 29 개 JSON/CSV, 모델 29개, 에포크 450개, 로그) |

```bash
bash yolo_phase2_muzoko.sh db          # 조합별 요약
bash yolo_phase2_muzoko.sh save        # 기록 · 모델 · DB 내보내기(CSV)를 develop_RL 폴더에 저장
```

**처음 40 에포크에 볼 것**: `status` 의 "첫 물건이 키 큰 것 · 하나라도 담음" (2차 학습은 137번 중 0번) → 벽 넘기가 작동하면 크게 올라야 합니다.
**처음 400 에포크에 볼 것**: 다 담음 비율 ↑, 정책 탓 실패율, 놓기 점수 ↑, 엔트로피가 급히 1 아래로 떨어지지 않음, 평가 짝 비교가 "개선".
집기 실패율이 20%를 넘으면 물건 간격(`ws/src/mujoco_sim/mujoco_sim/layout.py` `GAP_MM`, 지금 15 mm)을 20 mm로 올려 보세요.

## 7. 음성 주문으로 (`yolo_phase2_stt/`)

```bash
bash yolo_phase2_stt/stt.sh check      # 음성만 (시뮬 없이)
bash yolo_phase2_stt/stt.sh rl         # 터미널 1
bash yolo_phase2_stt/stt.sh loop       # 터미널 2
TOTAL=800 bash yolo_phase2_stt/stt.sh auto
```

- 조합 → 문장 → 합성(edge-tts) → 잡음 → STT(OpenAI) → 해석(음성 노드와 같은 코드) → 조합과 같으면 주문, 다르면 다시 말하기 3번.
- **음성 + 적재 + 제어 + CV 한 번 = 1 에포크.** 음성 실패는 적재 학습에 넣지 않고 `demo/runs/voice_log.jsonl`에 남깁니다.
- OpenAI 키를 물어봅니다 (저장 안 함, 800 에포크에 약 2달러). 키 없이 Enter = 문장 그대로 · 규칙 해석.
- 자세한 설계는 `yolo_phase2_stt/README.md`.

## 8. 문제가 생기면

| 증상 | 확인 |
|---|---|
| `시뮬이 켜지지 않음` | `tail demo/runs/auto_server.log`, `bash yolo_phase2_muzoko.sh doctor` |
| `이 컴퓨터에 남김` | DB 연결 끊김. 나중에 `bash yolo_phase2_muzoko.sh db sync` |
| 밤새 돌렸는데 멈춤 | 충전기 · 절전 (`journalctl -b \| grep suspend`), `UNTIL` 시각 |
| `12번 이어서 에포크로 세지 못해 멈춥니다` | 장면 준비 실패 반복. `auto_loop.log`에서 `SCENE_NOT_READY` 이유 |
| 키 큰 물건이 상자로 옮기다 벽에 걸려 떨어짐 | 거점(box_hub)을 지나면 물건 아랫면이 벽보다 낮음 → 벽보다 높이 들고, 벽 바로 바깥에서 넘는 높이를 맞춘 뒤 수평으로 넘음 (`approach.carry_over`, 시뮬 켬 · 실제 로봇 끔, 12-02). 로그: `키 큰 물건: 거점 대신 들어 올려 옮김` |
| 키 큰 물건(다이제 · 초코비 · 초코픽)이 집다가 기울어짐 · 넘어짐 | 시뮬은 손가락 깊이 60 mm · 회전 마찰 .15로 고침 (12-02). 넘어진 경우는 외부 원인(가중치 0.3)으로 기록 (`실패 원인: 시뮬 고장 ['tipped']`) |
| 같은 물건 실패가 너무 많음 | `SIM_FAULTS=off`로 한 번 돌려 고장 없이도 실패하는지 비교 |
| 코드를 바꿨는데 반영 안 됨 | `bash yolo_phase2_muzoko.sh build` |

## 9. 2026-12-02 추가 동작 (4판)

| 기호 | 동작 | 켜는 곳 (시뮬 / 실물) | 코드 |
|---|---|---|---|
| C | 쥔 폭이 안 맞으면(빈손) 그리퍼를 벌리고 위로 뺀 뒤 **다른 변**으로 한 번 더 집기. 상자 안에서 손가락이 벽 · 옆 물건에 닿으면 대체 집기를 만들지 않음 (초코비 · 초코송이는 다른 변이 110 mm 를 넘어 해당 없음) | `pack.grasp_retry_other_side` true / false | `robot_control/pack_plan.py` `alt_pick`, `pack_server.py` |
| D | 상자에 가기 전(집기 · 들기 · 옮기기) 실패한 물건은 **건너뛰고 다음 물건**. 그 물건 위에 놓을 물건도 건너뜀 (`ITEM_SKIPPED` · `ITEM_NOT_TRIED` 알림) | RL 프로필 `pack.skip_failed` true | `packing_planner_node.py` |
| A | PPO 후보에 **눕힌 배치** 추가: 세운 채 쥘 옆 변이 그리퍼에 맞는 상자형 물건만 (취급주의 · 아이스팩 · 원기둥 제외) | `PPO_LYING=on` (시뮬 스크립트 기본) + `planner.yaml tipping.enabled` / 실물 off | `phase2.py` `_tip_grippable`, `phase2_plan.py` |
| E | 눕힌 계획 · 세워진 물건: **상자 안 계획 자리 바로 옆에 세워 놓고 윗부분(높이 75%)을 닫은 손가락으로 밀어** 계획 자리로 넘어뜨림. 바닥 자리이고 세울 자리 + 손가락 자리가 벽 · 먼저 놓인 물건과 안 겹칠 때 | `tipping.enabled` true · `mode: auto` / false | `robot_control/tip_motion.py`, `pack_plan.tipped_pick` |
| B | E 자리가 없으면: **작업대 멈춤턱**(x 360, y 10 mm, 높이 5 mm, +X 로 밂) 앞에 세워 놓고 밀어 넘어뜨린 뒤, 넘어진 예상 자리에서 다시 집어 계획 자리에 놓음 | 같은 설정. 시뮬은 멈춤턱 물체를 장면에 넣고 그 둘레(x 220~610, y −50~70)에는 물건을 놓지 않음 | 같은 파일, `mujoco_sim/scene.py` · `layout.py` |

**넘어진 결과 판단 (E)**: 따로 점수를 만들지 않고, 끝난 뒤 CV 사진의 바닥 칸과 계획 바닥 칸 차이(1칸 넘게 다르면 칸당 −1, 최대 −5, `foot_penalty`)가 점수에 들어가 정책이 배웁니다. 잘못 넘어져 칸이 달라지면 그 배치가 덜 뽑히게 됩니다.

**확인할 것 (status · 서버 로그)**
- 서버 로그 경고: `상자 안에서 밀어 눕히기 (E, 상자 x+)` · `작업대 멈춤턱에서 밀어 눕힌 뒤 다시 집기 (B; …)` · `다른 변 쥐기 없음 (…)`
- 눕힌 배치가 계속 실패하면 `PPO_LYING=off` 로 3판처럼 돌릴 수 있음
- 이번 판의 B · A · E 는 코드만 넣었고 시뮬에서 따로 검증하지 않았습니다 (C 는 시험 4개 통과). 처음 몇 에포크는 창(`VIEW_AUTO=true`)으로 눈으로 보세요

**실물**: `robot.yaml` 의 `tipping.enabled: false` · `grasp_retry_other_side: false` 그대로. 실물에 켜려면 멈춤턱 설치 · 위치 실측 후 제어 파트와 논의.

## 10. 2026-12-02 밤 추가 수정 (점수 규칙 item_v4)

| 항목 | 바뀐 것 | 파일 |
|---|---|---|
| 놓친 물건 | 잡은 줄 알았는데 안 담긴 물건도 다시 집기 3번 뒤 건너뛰고 다음 물건 | `packing_planner_node.py` |
| 다시 집기 | RL 프로필 `pack.verify_retry_max` 0 → 3. 다시 인식해 바뀐 위치로 집음. 넘어져 확인이 애매해도 다시 집기. 1번당 −2점 (`RETRY`) | `profiles.py`, `phase2_reward.py`, `yolo_final_loop.py` |
| 조합과 다름 | YOLO 가 못 본 물건이 있어도 본 물건으로 주문 진행 (기록 `undetected`, 벌점 없음). 평가는 그대로 안 셈 | `yolo_final_loop.py` |
| 눕히기 | 원통(다이제 · 초코픽) · 육각기둥(초코비)도 눕힌 자리 후보. 눕힌 원통 위에는 올리지 않음 | `planner.py` `PPO_TIP_SHAPES`, `phase2.py` |
| 무게 순서 | 더 가벼운 물건 위에 올리면 −5 (`STACK_HEAVY`). DB 무게가 비어 있으면 부피로 비교 | `phase2.py` `_stack_sign`, `phase2_reward.py` |
| 고장 없는 집기 실패 | 순서 정책이 가중치 1.0 으로 배움 | `phase2_reward.py` `PHYSICS_WEIGHT` |
| 시뮬 집기 | 다이제 조임 5 · 초코픽 4 mm, 다이제 · 초코픽 회전 마찰 0.30 | `robot_sim.yaml`, `scene.py` |

점수 규칙이 v4 로 바뀌어 가치망을 새로 시작하고, 이전 버전 기록은 학습에 쓰지 않습니다.

## 11. 결과 순서 · 순서 점수 · 정책 갱신 속도 (2026-12-02 밤, v4)

| 항목 | 바뀐 것 |
|---|---|
| 결과 순서 | 다시 인식하면 물건 번호(CAM-00N)가 바뀌어, 상품 ID 로 물건별 결과를 첫 계획 순서에 맞춤 (계획 노드 알림에 `product_id`) |
| 순서 점수 | 상자에 실제로 담긴 물건끼리만 비교 (어려운 물건을 뒤로 미루다 못 담아도 감점 없음) |
| 자리 벗어남 | 계획한 바닥 자리 중 CV 로 물건이 보이는 비율 < 60% → 최대 −5, 눕힌 원통 × 2 |
| 가치망 먼저 | 점수 규칙이 바뀐 뒤 첫 갱신은 가치망만 (`WARMUP_UPDATES=1`) |
| 갱신 폭 | 그 뒤 5번은 한 번에 바뀌는 최대 폭 0.08, 이후 0.05 |
| 순서 정책 학습률 | 순서 정책 머리(`actor_a`)만 × 2 (`ORDER_LR_MULT=2.0`, 자리 정책은 그대로) |
| status | 눕힌 배치 에포크 수 · 다 담음 · 자리 벗어남, 계속 실패하면 `PPO_LYING=off` 검토 표시 |
| 로컬 저장 | `LOCAL_OUT` 기본 `~/cobot2_rl/ws/src/packing_planner_2/results/mujoco_rl_v4` (v3 까지는 `mujoco_rl`) |

**소요 시간 (추정)**: 시뮬 정답 · 다시 집기 3번이면 에포크당 120~180초, 800 + 평가 75 에포크에 **약 30~45시간**.
다시 집기 1번(RL 프로필 `pack.verify_retry_max`)이면 약 22~32시간, YOLO 면 +40~50초/에포크.
먼저 40 에포크로 실제 시간을 보고 정하기:

```bash
cd ~/yolo_phase2_muzoko && bash yolo_phase2_muzoko.sh build
rm -f demo/runs/auto_goal
CV_AUTO=truth TOTAL=40 bash yolo_phase2_muzoko.sh auto
rm -f demo/runs/auto_goal
CV_AUTO=truth TOTAL=800 bash yolo_phase2_muzoko.sh auto       # 또는 UNTIL=08:00
bash yolo_phase2_muzoko.sh save                               # 기록 · 모델 · DB(CSV) 를 results/mujoco_rl_v4 로
```

## 12. v4 학습: 사전 1 에포크 → 결과 확인 → 본 400 (뒤에서 · 절전 막기 · DB 저장)

```bash
cd ~/yolo_phase2_muzoko && bash yolo_phase2_muzoko.sh build     # 처음 한 번
bash yolo_phase2_v4.sh start      # 사전 학습 1 에포크 (뒤에서, MuJoCo 창 띄움, 로그 따라 보기) → 끝나면 멈추고 결과 · 그림 표시
bash yolo_phase2_v4.sh result     # 에포크마다 결과 값: 물건별 점수 · 순서 · 무게 · 다시 집기 · 자리 · 바닥 + 마지막 그림(plan · final · compare) 열기
bash yolo_phase2_v4.sh status     # 결과 확인 (단계 · 점수 · 끝난 이유)
bash yolo_phase2_v4.sh db         # DB 연결 확인 + v4 기록 · 갱신 보기
bash yolo_phase2_v4.sh main       # 괜찮으면 본 학습 400 에포크 (뒤에서)
bash yolo_phase2_v4.sh log        # 로그 보기 (Ctrl+C 는 보기만 끝냄)
bash yolo_phase2_v4.sh stop       # 멈춤 → start(사전) · main(본) 으로 이어서
```

- MuJoCo 창: 기본으로 띄움 (사전 학습 속도 2배, 본 학습 8배). 끄려면 `VIEW_AUTO=false`, 속도는 `SPEED_AUTO=4`
- 사전 학습 1 에포크는 동작 확인용. 정책 갱신은 본 학습 첫 묶음(10 에포크)에 같이 들어가고, 첫 갱신은 가치망만 맞춤
- 저장: 에포크마다 MongoDB(RLEpisode · RLUpdate) + 로컬(`demo/runs/episodes`, `results/mujoco_rl_v4`). 단계가 끝나면 DB 를 로컬로 한 번 더 백업(`demo/runs/backup_v4`, `results/mujoco_rl_v4/db_export`). DB 가 잠깐 끊기면 로컬에 남았다가 다음 연결 때 올라감
- 절전 · 대기 절전 · 덮개 닫힘 절전을 막음. 충전기는 꽂아 두기. 오류로 끝나면 1분 뒤 이어서 (최대 5번)

DB 보기:
```bash
bash yolo_phase2_muzoko.sh db check                                  # 연결 · 문서 수
bash yolo_phase2_muzoko.sh db recent --version item_v4 --last 30     # 최근 v4 에포크 · 갱신
bash yolo_phase2_muzoko.sh db summary --version item_v4              # 조합별 성공 · 평균 점수
bash yolo_phase2_muzoko.sh db models                                 # 갱신마다 모델 번호
bash yolo_phase2_muzoko.sh db export --output /tmp/rl_csv            # CSV 로 내보내기
```
웹: MongoDB Atlas → 클러스터 ai-smart-packing → Browse Collections → AI_Smart_Packing_Robot → RLEpisode, 필터 `{"score_version": "item_v4"}`
