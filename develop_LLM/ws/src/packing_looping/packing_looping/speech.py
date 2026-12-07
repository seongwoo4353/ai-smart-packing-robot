"""알림 → 짧은 말 · 말하기 엔진 (ROS 없음). ros/speaker.py 가 씀.

엔진은 voice_processing/tts.py 의 EdgeTTS · ConsoleTTS 를 복사해 줄임 (다른 패키지는 고치지 않고 복사해서 씀, CLAUDE.md).
캐시 규칙도 같게 둬서 음성 노드 · 안내 방송과 mp3 캐시(~/.cache/cobot2_tts)를 같이 쓴다.
"""
from __future__ import annotations

import hashlib
import os
import shutil
import subprocess

# /alert code → 말할지. 값이 None 이면 알림 text 를 줄여서 말함, 문자열이면 그 문장.
SPEAK_CODES = {
    "BOX_SELECTED": None,
    "ORDER_DONE": "포장을 마쳤습니다.",
    "ORDER_CANCELLED": "주문을 취소했습니다.",
    "PLAN_FAILED": None,
    "NOT_READY": None,
    "LOOK_FAILED": None,
    "NO_ITEMS": None,
    "BAD_ORDER": None,
    "ORDER_BUSY": None,
    "HOME_FAILED": None,
}


def shorten(text: str, limit: int = 70) -> str:
    """말하기 좋게: 긴 설명(— 뒤 · 괄호)을 자르고 길이 제한."""
    t = str(text or "").strip()
    for sep in (" — ", " ("):                    # 긴 설명 · 덧붙인 괄호
        i = t.find(sep)
        if i > 0:
            t = t[:i]
    while t.count("(") > t.count(")"):          # 닫히지 않은 괄호는 그 앞까지
        t = t[:t.rfind("(")].rstrip()
    if len(t) > limit:
        t = t[:limit].rstrip() + "…"
    return t


def alert_to_speech(d: dict) -> str | None:
    """/alert JSON → 말할 문장 (말 안 하면 None)."""
    if not isinstance(d, dict):
        return None
    code = str(d.get("code", ""))
    if code not in SPEAK_CODES:
        return None
    fixed = SPEAK_CODES[code]
    if code == "ORDER_DONE" and "부분 완료" in str(d.get("text", "")):
        return "일부만 포장했습니다. 화면을 확인해 주세요."
    return fixed or shorten(d.get("text", "")) or None


class ConsoleTTS:
    name = "console"

    def __init__(self, log=print):
        self.log = log

    def speak(self, text: str) -> None:
        self.log(f"[말하기] {text}")


class EdgeTTS:
    """edge-tts 로 mp3 (캐시) → ffplay 재생. 끝날 때까지 기다림 (한 번에 한 문장)."""
    name = "edge"

    def __init__(self, voice: str = "", rate: str = "+5%", cache_dir: str = "~/.cache/cobot2_tts", log=print):
        import importlib.util
        if importlib.util.find_spec("edge_tts") is None:   # 없으면 ImportError → auto 는 로그로만
            raise ImportError("edge_tts 없음 (pip install edge-tts)")
        self.voice, self.rate = voice or "ko-KR-SunHiNeural", rate
        self.cache_dir, self.log = os.path.expanduser(cache_dir), log

    def audio_file(self, text: str) -> str:
        key = f"edge|{self.voice}|{self.rate}|{text}"
        path = os.path.join(self.cache_dir, hashlib.sha1(key.encode("utf-8")).hexdigest()[:16] + ".mp3")
        if not os.path.isfile(path):
            import asyncio
            import edge_tts
            os.makedirs(self.cache_dir, exist_ok=True)
            tmp = path + ".part"
            asyncio.run(edge_tts.Communicate(text, self.voice, rate=self.rate).save(tmp))
            os.replace(tmp, path)
        return path

    def speak(self, text: str) -> None:
        self.log(f"[말하기] {text}")
        path = self.audio_file(text)
        if not shutil.which("ffplay"):
            raise RuntimeError("ffplay 없음 (sudo apt install ffmpeg)")
        subprocess.run(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", path], check=False, timeout=60)


def make_engine(backend: str = "auto", log=print, voice: str = ""):
    if backend == "console":
        return ConsoleTTS(log)
    if backend in ("edge", "auto"):
        try:
            return EdgeTTS(voice=voice, log=log)
        except ImportError as e:
            if backend == "edge":
                raise
            log(f"[말하기] edge-tts 없음 → 로그로만: {e}")
            return ConsoleTTS(log)
    raise ValueError(f"모르는 말하기 엔진: {backend} (auto · edge · console)")


class SpeechQueue:
    """한 번에 한 문장 (줄 세움). 같은 문장이 dedup_s 안에 또 오면 한 번만. 줄이 max_len 넘으면 옛것부터 버림."""

    def __init__(self, clock, dedup_s: float = 3.0, max_len: int = 5):
        self.clock, self.dedup_s, self.max_len = clock, dedup_s, max_len
        self.items: list[str] = []
        self._last: dict[str, float] = {}

    def put(self, text: str | None) -> bool:
        if not text:
            return False
        now = self.clock()
        if now - self._last.get(text, -1e9) < self.dedup_s:
            return False
        self._last[text] = now
        self.items.append(text)
        del self.items[:-self.max_len]
        return True

    def get(self) -> str | None:
        return self.items.pop(0) if self.items else None
