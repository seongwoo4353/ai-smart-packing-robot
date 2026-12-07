# RL 종합 자료 (제어 파트, 2026-12-03)

결과 보고서의 "강화학습 잡기 보정" 부분에 쓸 자료 묶음입니다.

## 먼저 볼 것

1. **`RL종합_보고서용.html`**: 더블클릭하면 브라우저에서 열립니다. 그림이 파일 안에 들어 있어 인터넷 없이 열립니다.
2. 보고서에 글을 옮길 때는 **`RL종합_보고서용.md`**(같은 내용의 원문)를 복사하면 편합니다.
3. 그림은 `그림/`, 표는 `표/`(csv, 엑셀에서 열림)에 따로 있습니다.

## 꼭 지켜 주실 점 (수치를 쓸 때)

- 모든 수치는 **시뮬레이션** 결과입니다. 실물 결과는 아직 없습니다 ("진행 중"으로 표기).
- 성공률은 **같은 기준선 버전끼리만** 비교해 주세요 (예: 61 %(v0, 3종)와 91 %(v1.6, 7종)는 서로 비교하면 안 됩니다).
- 성공률 상승의 대부분은 시뮬을 실물에 맞춘 **규칙 개선** 덕분이고, RL 은 그 위에 **+3 %p**(91 → 94 %, p = 0.003)를 더했습니다.
- 잔차 RL 2차는 학습을 **한 번(seed 1개)**만 했습니다.

## 폴더 안내

| 폴더 · 파일 | 내용 | 보고서에 쓰나 |
|---|---|---|
| `RL종합_보고서용.html` / `.md` | 본문 (흐름 · 결과 · 설계 · 한계) | 예 |
| `그림/` | 그림 10장 (아래 표) | 예 |
| `표/` | 본문 표의 csv + 물건 DB(`물건DB_mongo_seed.json`) | 예 |
| `모델/잔차RL2차_best/` | 최종 정책 모델(`best_model.zip`), 학습 설정(`config.json`), 판별 학습 기록, 물건·자세별 보정값 | 참고 |
| `기준선/` | 규칙 vs 정책 300판 판별 결과 csv, 원본 DB 2개 (sqlite) | 검증용 |
| `핵심코드/` | 보상 · 관측 · 행동 · 학습 설정 코드, 그림을 만든 스크립트 | 참고 |
| `시뮬코드/` | 시뮬 전체 코드 (모델을 다시 돌릴 때 필요) | 아니오 |
| `근거기록/` | 수치가 나온 작업 기록 원본 (노트북 · 맥) | 검증용 |

## 그림 목록

| 파일 | 내용 | 본문 위치 |
|---|---|---|
| `1_기준선_계단.png` | 기준선 버전별 규칙 성공률 + RL 위치 | 4.1 |
| `2_물건자세별_성공률.png` | 물건 · 자세 15가지, 규칙 vs 잔차 RL | 4.3 |
| `3_실패원인.png` | 실패 원인별 판 수 | 4.3 |
| `4_짝비교_2x2.png` | 같은 300판 짝 비교 (12 : 1) | 4.2 |
| `5_정책보정값.png` | RL 이 고른 보정값 4개 | 5.3 |
| `6_잔차2차_학습곡선.png` | 잔차 RL 2차 학습 곡선 | 4.5 |
| `7_실패한시도_학습곡선.png` | 실패한 RL 시도 3개 vs 잔차 RL | 1 |
| `8a_실물_시뮬_구성.png` | 실물 로봇 · 손목 카메라 vs 시뮬 | 2 |
| `8b_실물_시뮬_물건.png` | 실물 과자 vs 시뮬 7종 | 2 |
| `8c_한판_동작순서_규칙vs정책.png` | 같은 판, 규칙(실패) vs 정책(성공) 동작 순서 | 4.4 |

## DB 파일 여는 법

`기준선/*.sqlite` 는 [DB Browser for SQLite](https://sqlitebrowser.org/) 로 열 수 있습니다. 보고서에 필요한 숫자는 이미 csv 로 뽑아 두었으므로 열지 않아도 됩니다.

- `runs`: 실행 목록 (run_id, 종류, 메모, 설정)
- `episodes`: 판별 결과 (물건, 자세, 결과, 힘, 미끄러짐 mm …)
- `evals`: 학습 중 평가 결과

## 문의

제어 파트 담당에게 물어봐 주세요.

---

## 부록: 다시 만들기 (제어 담당용)

결과가 추가되면 아래 순서로 그림과 zip 을 다시 만듭니다. 경로는 제어 담당 노트북 기준입니다.

```bash
cd ~/ws_cobot2_pjt/cobot2/history/history_제어/2026-12-03_RL종합/만들기
python3 make_figures.py                                   # 그림 1~7, 표 csv

cd ~/ws_cobot2_pjt/cobot2/ws/src/cobot2_sim                # 시뮬 화면 (화면 없이 렌더링)
S=~/ws_cobot2_pjt/cobot2/history/history_제어/2026-12-03_RL종합/만들기/make_sim_images.py
M=~/ws_cobot2_pjt/cobot2/cobot2_mac_results_2026-12-03/cobot2_rl_runs/2026-12-03_0023_residual7/best/best_model.zip
MUJOCO_GL=egl ~/cobot2_sim_venv/bin/python $S --seed 100103 --azimuth 120 --elevation -12 --distance 0.65
MUJOCO_GL=egl ~/cobot2_sim_venv/bin/python $S --seed 100103 --azimuth 120 --elevation -12 --distance 0.65 --model $M
MUJOCO_GL=egl ~/cobot2_sim_venv/bin/python $S --lineup

cd ~/ws_cobot2_pjt/cobot2/history/history_제어/2026-12-03_RL종합/만들기
python3 make_photo_figures.py                             # 그림 8a~8c
python3 make_package.py                                   # ~/RL종합_2026-12-03.zip
```

모델로 판을 다시 돌리기 (예: 300판 평가):

```bash
cd 시뮬코드/cobot2_sim
PYTHONPATH=.:../robot_control python tools/play_residual_policy.py --help
```
