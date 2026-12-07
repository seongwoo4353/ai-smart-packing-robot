"""2026-11-29 개선 1 · 2: 음성 노드 edge TTS · 작업 중 새 주문 막기 · 주문 끝 알림 (마이크 · 인터넷 · ROS 없이)."""
import json
import time
from types import SimpleNamespace as N

import pytest

from voice_processing import tts
from voice_processing.config import RESPONSES


def test_make_tts_backends():
    assert tts.make_tts("console").name == "console"
    with pytest.raises(ValueError):
        tts.make_tts("nope")
    pytest.importorskip("edge_tts")
    e = tts.make_tts("edge", voice="", cache_dir="/tmp/x")
    assert e.name == "edge" and e.voice == "ko-KR-SunHiNeural"
    assert tts.make_tts("auto").name == "edge"


def test_make_tts_auto_falls_back_to_console_without_edge(monkeypatch):
    def no_edge(*a, **k):
        raise ImportError("edge_tts")
    monkeypatch.setattr(tts, "EdgeTTS", no_edge)
    assert tts.make_tts("auto", log=lambda *_: None).name == "console"
    with pytest.raises(ValueError):
        tts.make_tts("edge")


def test_edge_uses_cache_and_shares_key_with_announcer(tmp_path, monkeypatch):
    pytest.importorskip("edge_tts")
    e = tts.EdgeTTS(cache_dir=str(tmp_path), log=lambda *_: None, play=False)
    calls = []

    class FakeCommunicate:
        def __init__(self, text, voice, rate):
            calls.append(text)

        async def save(self, path):
            open(path, "wb").write(b"mp3")
    import edge_tts
    monkeypatch.setattr(edge_tts, "Communicate", FakeCommunicate)
    p1 = e.audio_file(RESPONSES["wake"])
    p2 = e.audio_file(RESPONSES["wake"])
    assert p1 == p2 and calls == [RESPONSES["wake"]]                 # 두 번째는 캐시
    try:                                                              # 안내 방송과 같은 캐시 파일 이름
        from ui.speech import EdgeEngine, cache_path
        assert cache_path(str(tmp_path), EdgeEngine(), RESPONSES["wake"]) == p1
    except ImportError:
        pass


def _fake_node():
    from voice_processing.voice_order_node import VoiceOrderNode as V
    logs = []
    log = N(info=logs.append, warn=logs.append)
    node = N(working_since=None, inventory={"빼빼로": 1}, busy_timeout_s=60.0, get_logger=lambda: log)
    node.on_alert = lambda msg: V.on_alert(node, msg)
    node.is_working = lambda: V.is_working(node)
    return node


def _alert(code, kind="plan_failed"):
    return N(data=json.dumps({"code": code, "kind": kind, "text": "t"}, ensure_ascii=False))


def test_busy_until_order_end_alert():
    pytest.importorskip("rclpy")
    n = _fake_node()
    assert not n.is_working()
    n.working_since = time.monotonic()                                # /order 보냄
    for going in ("BOX_SELECTED", "ITEMS_LEFT", "BOX_FULL", "ORDER_BUSY"):
        n.on_alert(_alert(going))
        assert n.is_working()                                         # 주문 진행 중 알림
    n.on_alert(_alert("stop_OK", kind="manual"))
    assert n.is_working()                                             # 수동 조작 알림은 계획 끝 알림을 기다림
    n.on_alert(_alert("ORDER_DONE", kind="order_done"))
    assert not n.is_working() and n.inventory is None                 # 담은 물건 수량은 비움
    n.working_since, n.inventory = time.monotonic(), {"빼빼로": 1}
    n.on_alert(_alert("RETRY_EXCEEDED"))
    assert not n.is_working() and n.inventory == {"빼빼로": 1}        # 실패: 선반에 남았을 수 있어 그대로
    n.working_since = time.monotonic() - 61.0
    assert not n.is_working()                                         # 끝 알림이 안 와도 시간 지나면 풀림
    n.on_alert(N(data="not json"))


def test_busy_response_text():
    assert "작업 중" in RESPONSES["busy"] and "헬로 로키" in RESPONSES["busy"]
