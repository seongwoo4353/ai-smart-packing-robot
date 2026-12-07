# fastpack — LLM 없이 가장 작은 상자를 빨리 정하는 적재 풀이

설계: `docs/Phase2_수학계획.html` §10 (2026-11-30). 그리퍼 여유는 보지 않음 (적재만).

| 파일 | 하는 일 | 설계 번호 |
|---|---|---|
| `cache.py` | 저장된 답. 키 = 상품별 개수 + 규칙 + 상자 목록 (JSON, 나중에 MongoDB) | 2 |
| `bounds.py` | 하한 B0 치수 · B1 부피 · B2 바닥×층 · B3 가운데 기둥 · B4 가운데 단면 · R2 차가운 것 아래 | 3 |
| `search.py` | EMS 첫 답 → 분기 한정 (지연 후보 · 조건 즉시 가지치기 · 전치표 · 한도) | 4, 5 |
| `solve.py` | 상자 종류 병렬 + 한도 → fit / no_fit / unknown, 선후 DAG 출력 (순서 DP 없음) | 6, 8 |
| `bench.py` | plan-agents eval 장면으로 결정 · 계산 시간 비교 | 9 |

```bash
cd ws/src/plan-agents/test
python3 -m fastpack.bench                      # 26 장면 전체 → runs/fastpack_<시각>/summary.md
python3 -m fastpack.bench s1_four --time 5     # 장면 고르기, 상자 하나 한도(초)
python3 -m fastpack.bench --serial             # 병렬 끄고 비교
python3 -m fastpack.bench --cache /tmp/pc.json # 저장된 답 사용
python3 -m pytest tests/test_fastpack.py -q    # 조건 검사 = check_rules, 하한 건전성, 캐시
```

코드에서:

```python
from fastpack import solve
from fastpack.common import BoxSpec
r = solve(items, [BoxSpec("1", (211, 180, 90)), ...], cfg)   # items = agent.packing_engine.make_items(...)
r["box_ids"], r["boxes"][0]["placements"], r["boxes"][0]["dag"], r["unknown"]
```

2026-11-30 측정 (26 장면, 한도 5 s, 병렬 3): 계산 합 766.8 s → 24.4 s, 최대 268.2 s → 6.5 s.
상자 결정: baseline 과 같음 21 · 더 작음 5 (그리퍼 여유 제거 효과) · 더 큼 0. 최종 검사 26/26 통과.
"모름" 7 번 (작은 상자를 한도 안에 못 정함 → 더 큰 상자 답 사용). 남은 시간은 대부분 이 한도 대기.
