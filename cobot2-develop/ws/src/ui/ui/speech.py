"""안내 방송 소리 내기. 엔진을 바꿔 끼울 수 있고, 만든 소리는 디스크에 저장해 다음부터 바로 재생 (2026-11-29).

엔진 (announcer 노드 파라미터 tts)
  edge    : Microsoft Edge 신경망 음성 (pip edge-tts, 키 없음 · 무료, 인터넷 필요). 기본 음성 ko-KR-SunHiNeural  ← 추천
  openai  : OpenAI gpt-4o-mini-tts (voice_processing 과 같은 키). 2026-11-29 확인: 현재 키 프로젝트는 권한 없음 (403)
  console : 소리 없이 로그만
  auto    : edge → openai → console 순서로 되는 것
같은 (엔진, 음성, 속도, 문장) 은 cache_dir 에 한 번만 만든다 → 정해진 안내 문장은 두 번째부터 인터넷 없이 0 초.
재생: mp3 = ffplay, wav = aplay (둘 다 이 PC 에 있음, 2026-11-29 확인).
"""
from __future__ import annotations

import hashlib
import os
import shutil
import subprocess


class Engine:
    name = "base"
    ext = "mp3"

    def synthesize(self, text: str, path: str) -> None:
        raise NotImplementedError

    def key(self) -> str:
        return self.name


class EdgeEngine(Engine):
    name, ext = "edge", "mp3"

    def __init__(self, voice: str = "ko-KR-SunHiNeural", rate: str = "+5%"):
        import edge_tts   # noqa: F401  (없으면 ImportError → auto 는 다음 엔진)
        self.voice, self.rate = voice, rate

    def key(self):
        return f"edge|{self.voice}|{self.rate}"

    def synthesize(self, text, path):
        import asyncio
        import edge_tts
        asyncio.run(edge_tts.Communicate(text, self.voice, rate=self.rate).save(path))


class OpenAIEngine(Engine):
    name, ext = "openai", "wav"

    def __init__(self, model: str = "gpt-4o-mini-tts", voice: str = "alloy",
                 instructions: str = "밝고 또렷한 한국어 안내 방송 말투로, 조금 빠르게"):
        from openai import OpenAI
        key = os.getenv("OPENAI_API_KEY")
        if not key:
            from voice_processing.config import load_api_key   # 음성 파트 resource/.env
            key = load_api_key()
        self.client, self.model, self.voice, self.instructions = OpenAI(api_key=key), model, voice, instructions

    def key(self):
        return f"openai|{self.model}|{self.voice}|{self.instructions}"

    def synthesize(self, text, path):
        kw = {"instructions": self.instructions} if self.model.startswith("gpt-") else {}
        audio = self.client.audio.speech.create(model=self.model, voice=self.voice, input=text,
                                                response_format="wav", **kw)
        with open(path, "wb") as f:
            f.write(audio.read())


def make_engine(kind: str, voice: str = "", log=print) -> Engine | None:
    """kind 에 맞는 엔진. console 또는 만들 수 없으면 None (로그만)."""
    order = {"auto": ["edge", "openai"], "edge": ["edge"], "openai": ["openai"], "console": []}.get(kind)
    if order is None:
        raise ValueError(f"tts 는 auto | edge | openai | console: {kind!r}")
    for k in order:
        try:
            if k == "edge":
                return EdgeEngine(voice=voice or "ko-KR-SunHiNeural")
            return OpenAIEngine(voice=voice or "alloy")
        except Exception as e:   # 패키지 없음 · 키 없음
            log(f"[안내 방송] {k} 엔진 못 씀: {type(e).__name__}: {e}")
    return None


def cache_path(cache_dir: str, engine: Engine, text: str) -> str:
    h = hashlib.sha1(f"{engine.key()}|{text}".encode("utf-8")).hexdigest()[:16]
    return os.path.join(os.path.expanduser(cache_dir), f"{h}.{engine.ext}")


def player_command(path: str) -> list[str] | None:
    if path.endswith(".wav") and shutil.which("aplay"):
        return ["aplay", "-q", path]
    if shutil.which("ffplay"):
        return ["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", path]
    return None


class Speaker:
    """문장 → (캐시 또는 새로 만듦) → 재생. 실패하면 로그만 남기고 넘어간다 (작업 흐름은 멈추지 않음)."""

    def __init__(self, engine: Engine | None, cache_dir: str = "~/.cache/cobot2_tts", log=print, play=True):
        self.engine, self.cache_dir, self.log, self.play = engine, cache_dir, log, play
        self.name = engine.name if engine else "console"

    def audio_file(self, text: str) -> str | None:
        if self.engine is None:
            return None
        path = cache_path(self.cache_dir, self.engine, text)
        if not os.path.isfile(path):
            os.makedirs(os.path.dirname(path), exist_ok=True)
            tmp = path + ".part"
            self.engine.synthesize(text, tmp)
            os.replace(tmp, path)
        return path

    def speak(self, text: str) -> None:
        self.log(f"[안내 방송] {text}")
        try:
            path = self.audio_file(text)
            if path and self.play:
                cmd = player_command(path)
                if cmd is None:
                    self.log("[안내 방송] 재생 프로그램 없음 (ffplay · aplay)")
                    return
                subprocess.run(cmd, check=False, timeout=60)
        except Exception as e:
            self.log(f"[안내 방송 실패 → 로그로 대신] {type(e).__name__}: {e}")
