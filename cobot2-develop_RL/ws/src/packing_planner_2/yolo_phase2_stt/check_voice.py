#!/usr/bin/env python3
"""음성만 확인 (시뮬 · 로봇 없이): 조합 → 문장 → 합성 → 잡음 → STT → 해석 → 조합과 같은지 (2026-12-02).

  python3 check_voice.py --tts edge --snr 15 30 --n 5
"""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "ws/src/voice_processing")]
import numpy as np                                             # noqa: E402

import utterances                                              # noqa: E402
import voice_sim                                               # noqa: E402

SAMPLES = [{"오레오": 2, "마이쮸": 1}, {"빼빼로": 1, "초코송이": 2}, {"다이제": 1, "초코비": 1, "초코픽": 1},
           {"마이쮸": 3, "오레오": 1}, {"초코픽": 2, "빼빼로": 1, "다이제": 2}]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--tts", default="edge", choices=("edge", "openai", "text"))
    ap.add_argument("--snr", type=float, nargs=2, default=(15.0, 30.0))
    ap.add_argument("--n", type=int, default=5)
    a = ap.parse_args()
    client = voice_sim.client_or_none()
    tts = a.tts if client is not None else "text"
    v = voice_sim.Voice(tts, cache=HERE.parent / "demo/runs/voice_cache", snr_db=tuple(a.snr), client=client)
    print(f"합성 {tts} · STT {'OpenAI' if client else '없음 (키 없음 → 문장 그대로)'} · 해석 {'OpenAI' if client else '규칙'}")
    rng, good = np.random.default_rng(0), 0
    for k, combo in enumerate(SAMPLES[:a.n]):
        said = utterances.utterance(combo, seed=k)
        h = v.hear(said, rng)
        order = v.parse(h["heard"], f"CHECK-{k}")
        ok = order["order_status"] == "ok" and utterances.same_order(order["items"], combo)
        good += ok
        print(f"{'O' if ok else 'X'} 말함: {said}\n  들음: {h['heard']!r} (잡음 {h['snr_db']} dB)\n  해석: {order['order_status']} {order['items']}")
    print(f"\n{good}/{min(a.n, len(SAMPLES))} 맞음")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
