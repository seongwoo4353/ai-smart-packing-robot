#!/usr/bin/env python3
"""음성 주문 → 적재 계획 강화학습 → 동작 제어 → CV 확인 (MuJoCo). 이 전체 한 번 = 1 에포크 (2026-12-02).

demo/test/yolo_final_loop.py 를 그대로 쓰고, 주문하는 단계만 바꾼다:
  조합 → 사람이 말할 법한 문장(utterances.py) → 음성 합성 + 잡음 → STT → 해석(음성 노드와 같은 코드) → 조합과 비교
    같음  → /order 에 해석한 물건을 담아 보냄 → 계획(PPO) → 로봇 제어 → CV → 점수 기록 (10 · 20 에포크마다 갱신)
    다름  → 다른 말투로 다시 말함 (--tries 번까지). 끝내 다르면 VOICE_FAILED (음성 실패로 기록, 적재 강화학습에는 안 셈)
음성 실패는 적재 정책의 탓이 아니어서 적재 점수에 넣지 않는다. 음성 정확도는 demo/runs/voice_log.jsonl 에 따로 남긴다.

  python3 stt_loop.py --python <venv python> --checkpoint ppo.pt --sim [yolo_final_loop 옵션들] --tts edge --snr 15 30
"""
import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(HERE), str(ROOT / "demo/test"), str(ROOT / "ws/src/voice_processing")]
import numpy as np                                             # noqa: E402

import utterances                                              # noqa: E402
import voice_sim                                               # noqa: E402
import yolo_final_loop as loop                                 # noqa: E402

VOICE_LOG = loop.RUNS / "voice_log.jsonl"


def voice_options(argv):
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--tts", default="edge", choices=("edge", "openai", "text"))
    ap.add_argument("--snr", type=float, nargs=2, default=(15.0, 30.0), help="잡음 신호 대 잡음비 범위 (dB). 낮을수록 시끄러움")
    ap.add_argument("--tries", type=int, default=3, help="조합과 다르게 들으면 다시 말하는 횟수 (음성 노드 MAX_CLARIFY 2 + 처음 1)")
    ap.add_argument("--voice-seed", type=int, default=7)
    ap.add_argument("--stt-model", default="whisper-1")
    ap.add_argument("--llm-model", default="gpt-4o")
    return ap.parse_known_args(argv)


class VoiceOrder:
    """Orders.speak 대신: 가상 음성으로 주문을 받아 보낸다."""

    def __init__(self, opt, voice):
        self.opt, self.voice, self.last = opt, voice, None

    def __call__(self, orders, timeout, combo, number):
        rng = np.random.default_rng(abs(hash((self.opt.voice_seed, number, time.time_ns()))) % 2**32)
        order_id = time.strftime("VOICE-%Y%m%d-%H%M%S")
        tries = []
        for k in range(self.opt.tries):
            said = utterances.utterance(combo, seed=self.opt.voice_seed + number, variant=k)
            t0 = time.monotonic()
            try:
                h = self.voice.hear(said, rng)
                order = self.voice.parse(h["heard"], order_id)
            except Exception as e:                                # 인터넷 · 키 문제: 음성 실패로 기록하고 다음 에포크
                h, order = {"said": said, "heard": "", "error": f"{type(e).__name__}: {e}"}, {"order_status": "error", "items": []}
            ok = order.get("order_status") == "ok" and utterances.same_order(order.get("items"), combo)
            tries.append({**h, "status": order.get("order_status"), "items": order.get("items"), "ok": ok,
                          "seconds": round(time.monotonic() - t0, 2)})
            print(f"  [음성 {k + 1}] 말함: {said}\n           들음: {h.get('heard')!r} → {order.get('order_status')} "
                  f"{order.get('items')} {'= 조합과 같음' if ok else '≠ 조합'}", flush=True)
            if ok:
                break
        self.last = {"combo": combo, "tries": tries, "ok": tries[-1]["ok"], "tts": self.opt.tts}
        with VOICE_LOG.open("a") as f:
            f.write(json.dumps({"time": time.strftime("%Y-%m-%d %H:%M:%S"), **self.last}, ensure_ascii=False) + "\n")
        if not self.last["ok"]:
            orders.order_id, orders.codes, orders.end = "", [], None
            return "VOICE_FAILED"
        order = {**order, "order_id": order_id, "raw_text": tries[-1]["heard"]}
        return send(orders, timeout, order)


def send(orders, timeout, order):
    """Orders.send 와 같되 해석한 물건(items)을 담아 보낸다."""
    orders.plan, orders.grips, orders.stuck, orders.stage = None, [], 0.0, ""
    orders.order_id, orders.codes, orders.end = order["order_id"], [], None
    orders.loaded_at = time.time()
    t = time.monotonic() + 5
    while orders.pub.get_subscription_count() == 0 and time.monotonic() < t:
        loop.rclpy.spin_once(orders.node, timeout_sec=0.1)
    if orders.pub.get_subscription_count() == 0:
        return "NO_PLANNER"
    msg = {k: order.get(k) for k in ("order_id", "order_status", "mode", "raw_text", "items", "conditions", "question")}
    orders.pub.publish(loop.String(data=json.dumps(msg, ensure_ascii=False)))
    t = time.monotonic() + timeout
    while orders.end is None and time.monotonic() < t:
        loop.rclpy.spin_once(orders.node, timeout_sec=0.2)
        if orders.pub.get_subscription_count() == 0:
            return "NO_PLANNER"
    return orders.end or "TIMEOUT"


def install(voice_order):
    """yolo_final_loop 의 주문 단계를 가상 음성으로 바꾼다 (epoch 이 조합을 알려 주도록 감쌈)."""
    original = loop.epoch

    def epoch(args, orders, number, combo, counts):
        orders.speak = lambda timeout, listen_s=None: voice_order(orders, timeout, combo, number)
        rec = original(args, orders, number, combo, counts)
        rec["voice"] = voice_order.last
        return rec
    loop.epoch = epoch


def main():
    opt, rest = voice_options(sys.argv[1:])
    client = voice_sim.client_or_none()
    if client is None and opt.tts != "text":
        print("OPENAI_API_KEY 가 없어 음성 인식(STT)을 못 합니다 → 문장 그대로 · 규칙 해석 (--tts text 와 같음)")
        opt.tts = "text"
    voice = voice_sim.Voice(opt.tts, cache=loop.RUNS / "voice_cache", snr_db=tuple(opt.snr), client=client,
                            stt_model=opt.stt_model, llm_model=opt.llm_model)
    print(f"가상 음성 주문: 합성 {opt.tts} · 잡음 {opt.snr[0]:.0f} ~ {opt.snr[1]:.0f} dB · STT {'OpenAI ' + opt.stt_model if client else '없음'}"
          f" · 해석 {'OpenAI ' + opt.llm_model if client else '규칙'} · 다시 말하기 {opt.tries}번")
    install(VoiceOrder(opt, voice))
    sys.argv = [sys.argv[0], *rest, "--voice"]
    return loop.main()


if __name__ == "__main__":
    sys.exit(main())
