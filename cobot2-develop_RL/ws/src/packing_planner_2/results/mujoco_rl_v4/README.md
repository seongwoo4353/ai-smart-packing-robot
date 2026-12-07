# MuJoCo 강화학습 결과 (점수 규칙 item_v4, 2026-12-02 ~)

`bash yolo_phase2_muzoko.sh auto` 가 에포크마다 이 폴더로 복사한다 (`LOCAL_OUT` 기본값). v3 까지는 `../mujoco_rl/`.

| 파일 | 내용 |
|---|---|
| `loop_log.jsonl` | 에포크마다 한 줄 (조합 · 끝난 이유 · 담긴 수 · 점수 · 설정). `score_version` 이 `item_v4` 인 줄이 이 규칙 |
| `update_log.jsonl` | 정책 갱신마다 한 줄 (`warmup` · `target_kl` · `order_lr_mult` · 가치망 오차) |
| `auto_loop.log` | auto 실행 기록 |
| `ppo_latest.pt` | 마지막 정책 모델 |
| `db_export/RLEpisode.csv` · `RLUpdate.csv` | `bash yolo_phase2_muzoko.sh save` 로 MongoDB(AI_Smart_Packing_Robot) 에서 내보낸 것 |
| `saved_at.txt` | 마지막 저장 시각 |

## v4 점수 · 학습 (v3 와 다른 점)
- 순서 점수: 상자에 실제로 담긴 물건끼리만 비교
- 무거운 물건을 더 가벼운 물건 위에 올림 −5 (DB 무게가 없으면 부피로 비교)
- 바뀐 위치로 다시 집기 1번당 −2 (최대 3번, 그 뒤 건너뜀)
- 계획 자리를 벗어남(CV 계획 자리 칸 비율 < 60%) 최대 −5, 눕힌 원통은 × 2
- 주입 고장 없는 집기 실패는 순서 정책이 가중치 1.0 으로 배움
- 첫 갱신은 가치망만, 그 뒤 5번은 한 번에 바뀌는 최대 폭 0.08 (이후 0.05), 순서 정책 학습률 × 2
