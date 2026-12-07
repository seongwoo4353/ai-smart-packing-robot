"""가상 음성 주문 시험 (2026-12-02). 인터넷 · 키 · 로봇 없이 돈다 (합성 · STT 는 가짜로 바꿔 시험)."""
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE.parent / "ws/src/voice_processing")]
import utterances                                              # noqa: E402
import voice_sim                                               # noqa: E402


def test_utterance_mentions_every_item_and_is_repeatable():
    combo = {"오레오": 2, "마이쮸": 1, "초코픽": 3}
    a, b = utterances.utterance(combo, 5), utterances.utterance(combo, 5)
    assert a == b and all(n in a for n in combo)
    assert len({utterances.utterance(combo, 5, v) for v in range(6)}) > 1            # 다시 말하면 다른 표현


@pytest.mark.parametrize("seed", range(30))
def test_rules_read_back_every_generated_sentence(seed):
    """규칙 해석이 만든 문장을 모두 바르게 읽는다 (키 없이 돌릴 때 기준)."""
    rng = np.random.default_rng(seed)
    names = list(voice_sim.NAMES)
    combo = {str(n): int(rng.integers(1, 4)) for n in rng.choice(names, size=int(rng.integers(1, 4)), replace=False)}
    said = utterances.utterance(combo, seed)
    assert utterances.same_order(voice_sim.rules(said), combo), said


def test_same_order():
    assert utterances.same_order([{"name": "오레오", "count": 1}, {"name": "오레오", "count": 1}], {"오레오": 2})
    assert not utterances.same_order([{"name": "오레오", "count": 1}], {"오레오": 2})
    assert not utterances.same_order([], {"오레오": 1})


def test_noise_has_the_requested_level():
    rng = np.random.default_rng(1)
    pcm = (np.sin(np.arange(16000) / 5) * 8000).astype(np.int16)
    out = voice_sim.Voice.add_noise(pcm, 20.0, rng)
    pad = int(.3 * voice_sim.SR)
    noise = out[pad:-pad].astype(float) - pcm
    snr = 10 * np.log10(np.mean(pcm.astype(float) ** 2) / np.mean(noise ** 2))
    assert abs(snr - 20.0) < 1.0 and len(out) == len(pcm) + 2 * pad


def test_hear_uses_synth_noise_and_stt(tmp_path):
    v = voice_sim.Voice("edge", cache=tmp_path)
    got = {}
    v.synth = lambda text, voice="": np.ones(1600, np.int16) * 1000

    class STT:
        def transcribe(self, pcm):
            got["n"] = len(pcm)
            return "오레오 두 개 포장해 줘"
    v.stt = STT()
    h = v.hear("오레오 두 개 포장해 줘", np.random.default_rng(0))
    assert h["heard"] == "오레오 두 개 포장해 줘" and 15 <= h["snr_db"] <= 30 and got["n"] == 1600 + 2 * int(.3 * voice_sim.SR)


def test_text_mode_skips_audio_and_parses_by_rules(tmp_path):
    v = voice_sim.Voice("text", cache=tmp_path)
    h = v.hear("빼빼로 하나랑 초코송이 두 개 담아 줘", np.random.default_rng(0))
    o = v.parse(h["heard"], "T1")
    assert h["heard"] == h["said"] and o["order_status"] == "ok"
    assert utterances.same_order(o["items"], {"빼빼로": 1, "초코송이": 2})
    assert v.parse("시청해 주셔서 감사합니다", "T2")["order_status"] == "no_speech"   # Whisper 가 지어낸 문장


def test_voice_order_retries_then_sends(monkeypatch):
    """처음엔 잘못 듣고, 다시 말하면 맞게 들음 → 해석한 물건을 담아 /order 로 보냄."""
    pytest.importorskip("rclpy")
    import stt_loop
    sent = {}
    monkeypatch.setattr(stt_loop, "send", lambda orders, timeout, order: sent.update(order) or "ORDER_DONE")
    monkeypatch.setattr(stt_loop, "VOICE_LOG", Path("/dev/null"))
    heard = iter(["오레오 한 개 포장해 줘", "오레오 두 개 포장해 줘"])

    class V:
        def hear(self, said, rng):
            return {"said": said, "heard": next(heard), "snr_db": 20.0, "voice": "x"}

        def parse(self, text, oid):
            return {"order_id": oid, "raw_text": text, "order_status": "ok", "mode": "simple", "items": voice_sim.rules(text),
                    "conditions": [], "question": ""}
    opt = stt_loop.voice_options(["--tts", "text"])[0]
    vo = stt_loop.VoiceOrder(opt, V())

    class O:
        pass
    assert vo(O(), 10, {"오레오": 2}, 1) == "ORDER_DONE"
    assert len(vo.last["tries"]) == 2 and vo.last["ok"] and sent["items"] == [{"name": "오레오", "count": 2}]


def test_voice_order_gives_up_after_tries(monkeypatch):
    pytest.importorskip("rclpy")
    import stt_loop
    monkeypatch.setattr(stt_loop, "VOICE_LOG", Path("/dev/null"))

    class V:
        def hear(self, said, rng):
            return {"said": said, "heard": "안녕하세요", "snr_db": 20.0, "voice": "x"}

        def parse(self, text, oid):
            return {"order_status": "not_order", "items": []}
    vo = stt_loop.VoiceOrder(stt_loop.voice_options(["--tries", "2"])[0], V())

    class O:
        pass
    assert vo(O(), 10, {"마이쮸": 1}, 3) == "VOICE_FAILED" and len(vo.last["tries"]) == 2 and not vo.last["ok"]
