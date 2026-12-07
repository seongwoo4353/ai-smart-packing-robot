# yolo_phase2_stt: 음성 주문 → 적재 계획 강화학습 → 동작 제어 (MuJoCo)

음성 주문을 받아 계획(PPO)이 상자와 자리를 고르고, 가상 로봇이 담고, CV로 확인해 점수를 기록합니다. **이 전체 한 번이 1에포크**입니다.
시뮬·계획·제어·DB 저장은 상위 `yolo_phase2_muzoko.sh`를 그대로 쓰고, **주문을 받는 단계만 가상 음성으로** 바꿨습니다.

## 1. 실행

```bash
cd ~/yolo_phase2_muzoko
bash yolo_phase2_stt/stt.sh check     # 음성만 확인 (시뮬 없이), 조합 5개
bash yolo_phase2_stt/stt.sh rl        # 터미널 1: 가상 로봇 · 계획 · 제어
bash yolo_phase2_stt/stt.sh loop      # 터미널 2: 음성 주문으로 에포크 반복
bash yolo_phase2_stt/stt.sh auto      # 혼자 오래 (TOTAL=800), 끊기면 다시 켬
```

- OpenAI 키를 물어봅니다 (STT·해석에 씀, 저장 안 함). 키 없이 Enter를 누르면 문장을 그대로 쓰고 규칙으로 해석합니다(`TTS=text`와 같음).
- 선택:
  - `TTS=edge`(기본, 키 없음·인터넷) / `openai` / `text`
  - `SNR="15 30"`(잡음 dB 범위)
  - `TRIES=3`(다시 말하기 횟수)
  - 나머지 옵션은 `yolo_phase2_muzoko.sh`와 같습니다(`PRODUCTS`, `MIN_ITEMS`·`MAX_ITEMS`, `SIM_FAULTS`, `RLDB` …).
- 비용(키를 쓸 때): 에포크당 STT 약 3초 + 해석 1번이라, 800에포크에 약 2달러입니다(다시 말하기가 많으면 더 늘어남).

## 2. 가상 음성을 어떻게 만드나

```
조합 {"오레오": 2, "마이쮸": 1}
 → 문장 (utterances.py): "오레오 두 개랑 마이쮸 하나 포장해 줘" (수 읽기 · 이어 말하기 · 끝말을 섞음)
 → 음성 합성 (edge-tts 한국어 신경망 음성 3명 중 하나, 같은 문장은 demo/runs/voice_cache 에 저장)
 → 잡음 섞기 (SNR 15 ~ 30 dB, 앞뒤 0.3초 무음)
 → STT (voice_processing.SpeechToText, OpenAI whisper-1, 물건 이름 힌트)
 → 해석 (voice_processing.interpret + OrderParser, 음성 노드와 같은 프롬프트 · 검증)
 → 조합과 비교
     같음 → /order 에 해석한 물건을 담아 보냄 → 계획(PPO) → 가상 로봇 제어 → CV → 점수 → (20 에포크마다) PPO 갱신
     다름 → 다른 말투로 다시 말함 (TRIES 번까지) → 끝내 다르면 VOICE_FAILED
```

| 실제 음성 노드 | 가상 음성 | 이유 |
|---|---|---|
| 마이크 + VAD 녹음 | 합성한 음성을 바로 넣음 | 시뮬을 사람 없이 수백 번 돌리기 위해 |
| 호출어 "헬로 로키" | 건너뜀 | 호출어 모델은 합성 음성으로 확실히 깨워지지 않음 (따로 시험) |
| STT · 해석 · 검증 | **같은 코드** | 음성 인식 · 해석 오류가 실제처럼 나오게 |
| 수량 부족 · 되묻기 → 다시 듣기 (2회) | 조합과 다르면 다시 말하기 (`TRIES=3` = 처음 1 + 다시 2) | 같은 흐름 |

**음성 실패는 적재 강화학습에 넣지 않습니다.** 잘못 들은 주문은 계획 정책의 탓이 아니므로, 주문을 보내지 않고 다음 에포크로 넘어갑니다.
음성 정확도(들은 문장, 해석, 다시 말한 횟수, 잡음 크기)는 `demo/runs/voice_log.jsonl`에, 에포크 기록에는 `voice` 항목으로 남깁니다.

## 3. 파일

| 파일 | 하는 일 |
|---|---|
| `stt.sh` | 실행 (상위 `yolo_phase2_muzoko.sh`에 `LOOP_PY=stt_loop.py`를 넘김) |
| `stt_loop.py` | `demo/test/yolo_final_loop.py`의 주문 단계를 가상 음성으로 바꿔 실행 |
| `voice_sim.py` | 합성 · 잡음 · STT · 해석 |
| `utterances.py` | 조합 → 문장, 해석 결과와 조합 비교 |
| `check_voice.py` | 음성만 확인 |
| `test/test_stt_sim.py` | 시험 (인터넷 · 키 · 로봇 없이) |

```bash
cd ~/yolo_phase2_muzoko/yolo_phase2_stt && bash -c 'source /opt/ros/jazzy/setup.bash; source ../ws/install/setup.bash; python3 -m pytest -q test'
```

## 4. 확인한 것 / 아직

- 확인: 시험 37개 통과, `check`(키 없이 문장 그대로) 5/5
- 아직: edge-tts 합성 + OpenAI STT로 실제 음성을 거친 `check`, 시뮬과 함께 한 `loop` (직접 실행)
