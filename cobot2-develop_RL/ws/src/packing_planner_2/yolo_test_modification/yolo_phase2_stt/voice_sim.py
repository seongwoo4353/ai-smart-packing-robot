"""가상 음성 주문 (2026-12-02): 문장 → 음성 합성(TTS) → 잡음 섞기 → STT → 주문 해석. 마이크 · ROS 없이 동작.

실제 음성 노드(voice_processing)와 같은 STT(SpeechToText) · 해석(interpret + OrderParser)을 쓴다. 다른 점은 마이크 대신
합성한 음성을 바로 넣는다는 것과, 호출어("헬로 로키")를 건너뛴다는 것뿐이다.

  tts   edge   (기본, 키 없음 · 인터넷 필요, 한국어 신경망 음성) / openai (키 필요) / text (음성 없이 문장 그대로 = STT 를 건너뜀)
  stt   OpenAI whisper-1 (OPENAI_API_KEY 필요). 키가 없으면 tts=text 와 같이 문장 그대로
  해석  OpenAI LLM (음성 노드와 같은 프롬프트). 키가 없으면 간단한 규칙
합성한 음성은 cache 폴더에 저장해 같은 문장은 다시 만들지 않는다 (비용 · 시간).
"""
from __future__ import annotations

import hashlib
import os
import re
import subprocess
import tempfile
from pathlib import Path

import numpy as np

SR = 16000
NAMES = ("빼빼로", "오레오", "마이쮸", "다이제", "초코송이", "초코비", "초코픽")
NUM = {"하나": 1, "한": 1, "둘": 2, "두": 2, "셋": 3, "세": 3, "넷": 4, "네": 4, "다섯": 5}
EDGE_VOICES = ("ko-KR-SunHiNeural", "ko-KR-InJoonNeural", "ko-KR-HyunsuNeural")


def to_pcm(data: bytes) -> np.ndarray:
    """아무 음성 파일 바이트 → 16 kHz 모노 int16 (ffmpeg)."""
    out = subprocess.run(["ffmpeg", "-loglevel", "error", "-i", "pipe:0", "-f", "s16le", "-ac", "1", "-ar", str(SR), "pipe:1"],
                         input=data, capture_output=True, check=True)
    return np.frombuffer(out.stdout, dtype=np.int16).copy()


class Voice:
    def __init__(self, tts="edge", cache=None, snr_db=(15.0, 30.0), client=None, stt_model="whisper-1", llm_model="gpt-4o",
                 names=NAMES, log=print):
        self.tts, self.snr_db, self.log, self.names = tts, snr_db, log, list(names)
        self.cache = Path(cache or Path.home() / ".cache/yolo_phase2_stt")
        self.cache.mkdir(parents=True, exist_ok=True)
        self.client = client
        self.stt = self.parser = None
        if client is not None:
            from voice_processing.order_parser import OrderParser
            from voice_processing.speech_to_text import SpeechToText
            self.stt = SpeechToText(client, model=stt_model, item_names=self.names)
            self.parser = OrderParser(client, item_names=self.names, model=llm_model)

    # ---------------------------------------------------------------- 합성
    def synth(self, text: str, voice: str = "") -> np.ndarray:
        key = hashlib.sha256(f"{self.tts}|{voice}|{text}".encode()).hexdigest()[:20]
        f = self.cache / f"{key}.wav"
        if f.is_file():
            import scipy.io.wavfile as wav
            return wav.read(f)[1]
        if self.tts == "edge":
            import asyncio

            import edge_tts
            with tempfile.TemporaryDirectory() as d:
                mp3 = os.path.join(d, "a.mp3")
                asyncio.run(edge_tts.Communicate(text, voice or EDGE_VOICES[0]).save(mp3))
                pcm = to_pcm(Path(mp3).read_bytes())
        elif self.tts == "openai":
            r = self.client.audio.speech.create(model="gpt-4o-mini-tts", voice=voice or "alloy", input=text, response_format="wav")
            pcm = to_pcm(r.read() if hasattr(r, "read") else r.content)
        else:
            raise ValueError(f"tts {self.tts!r} 는 음성을 만들지 않음")
        import scipy.io.wavfile as wav
        wav.write(f, SR, pcm)
        return pcm

    @staticmethod
    def add_noise(pcm: np.ndarray, snr_db: float, rng: np.random.Generator) -> np.ndarray:
        """작업장 소리처럼 잡음을 섞는다 (신호 대 잡음비 snr_db). 앞뒤 0.3 초 무음도 붙인다 (녹음처럼)."""
        x = np.concatenate([np.zeros(int(.3 * SR)), pcm.astype(float), np.zeros(int(.3 * SR))])
        power = float(np.mean(pcm.astype(float) ** 2)) or 1.0
        noise = rng.normal(0, 1, len(x))
        noise = np.convolve(noise, np.ones(8) / 8, mode="same")                      # 고음을 줄인 잡음 (기계 소리에 가깝게)
        noise *= np.sqrt(power / 10 ** (snr_db / 10) / (np.mean(noise ** 2) or 1.0))
        return np.clip(x + noise, -32768, 32767).astype(np.int16)

    # ---------------------------------------------------------------- 듣기 · 해석
    def hear(self, text: str, rng: np.random.Generator) -> dict:
        """말한 문장 → {"said", "heard", "snr_db", "voice"}. 음성을 쓰지 않으면 heard = said."""
        if self.tts == "text" or self.stt is None:
            return {"said": text, "heard": text, "snr_db": None, "voice": None}
        voice = str(rng.choice(EDGE_VOICES)) if self.tts == "edge" else ""
        snr = float(rng.uniform(*self.snr_db))
        pcm = self.add_noise(self.synth(text, voice), snr, rng)
        return {"said": text, "heard": self.stt.transcribe(pcm), "snr_db": round(snr, 1), "voice": voice}

    def parse(self, heard: str, order_id: str) -> dict:
        from voice_processing.speech_to_text import is_noise_text
        if is_noise_text(heard):
            return {"order_id": order_id, "raw_text": heard, "order_status": "no_speech", "mode": "simple", "items": [],
                    "conditions": [], "question": ""}
        if self.parser is not None:
            from voice_processing.interpret import interpret
            return interpret(heard, self.parser, order_id)
        return {"order_id": order_id, "raw_text": heard, "order_status": "ok", "mode": "simple", "items": rules(heard),
                "conditions": [], "question": ""}


def rules(text: str) -> list:
    """키가 없을 때 쓰는 간단한 해석 (say.py 와 같은 규칙 + '다섯')."""
    items = []
    for n in NAMES:
        m = re.search(n + r"\s*(\d+|하나|한|둘|두|셋|세|넷|네|다섯)?", text)
        if m:
            w = m.group(1)
            items.append({"name": n, "count": int(w) if (w or "").isdigit() else NUM.get(w, 1)})
    return items


def client_or_none():
    """OpenAI 클라이언트 (키가 없으면 None)."""
    if not os.getenv("OPENAI_API_KEY"):
        return None
    from openai import OpenAI
    return OpenAI()
