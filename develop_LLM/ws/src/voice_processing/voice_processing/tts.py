"""TTS (Phase 1: 구성만).

엔진을 바꿔 끼울 수 있게 구조만 잡아 둔다.
- "console": 소리를 내지 않고 로그로만 출력 (기본값, 장치 · API 없이 동작)
- "openai" : OpenAI TTS API → 노트북 스피커로 재생 (모델 접근 권한 · 한국어 품질 확인 전, 미검증)
- "edge"   : Microsoft Edge 신경망 음성 (pip edge-tts, 키 없음 · 인터넷 필요) → ffplay 재생 (2026-11-29 개선 2)
             안내 방송(ui/speech.py EdgeEngine)과 같은 음성 · 같은 캐시 규칙. 만든 소리는 cache_dir 에 저장 →
             "네, 말씀하세요." 같은 정해진 문장은 두 번째부터 인터넷 없이 바로 재생
- "auto"   : edge → console (edge-tts 가 없으면 로그만)
- 새 엔진은 TTSBase 를 상속해 speak() 만 구현하고 make_tts() 에 등록한다.
"""
import hashlib
import io
import os
import shutil
import subprocess


class TTSBase:
    name = "base"

    def speak(self, text):
        raise NotImplementedError


class ConsoleTTS(TTSBase):
    name = "console"

    def __init__(self, log=print):
        self.log = log

    def speak(self, text):
        self.log(f"[TTS] {text}")


class OpenAITTS(TTSBase):
    """미검증: 이 API 프로젝트에서 TTS 모델 권한이 있는지 먼저 확인해야 한다."""
    name = "openai"

    def __init__(self, client, model="gpt-4o-mini-tts", voice="alloy", log=print):
        self.client = client
        self.model = model
        self.voice = voice
        self.log = log

    def speak(self, text):
        import scipy.io.wavfile as wav
        import sounddevice as sd

        audio = self.client.audio.speech.create(
            model=self.model, voice=self.voice, input=text, response_format="wav",
        )
        rate, data = wav.read(io.BytesIO(audio.read()))
        sd.play(data, rate)
        sd.wait()


class EdgeTTS(TTSBase):
    """edge-tts 로 mp3 를 만들어 ffplay 로 재생. 말이 끝날 때까지 기다린다 (녹음에 TTS 소리가 섞이지 않게)."""
    name = "edge"

    def __init__(self, voice="", rate="+5%", cache_dir="~/.cache/cobot2_tts", log=print, play=True):
        import edge_tts  # noqa: F401  (없으면 ImportError → auto 는 console)
        self.voice = voice or "ko-KR-SunHiNeural"
        self.rate = rate
        self.cache_dir = os.path.expanduser(cache_dir)
        self.log = log
        self.play = play

    def audio_file(self, text):
        """캐시 경로 (ui/speech.py cache_path 와 같은 규칙 → 안내 방송과 캐시를 같이 씀)."""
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

    def speak(self, text):
        self.log(f"[TTS] {text}")
        path = self.audio_file(text)
        if not self.play:
            return
        if not shutil.which("ffplay"):
            raise RuntimeError("ffplay 없음 (sudo apt install ffmpeg)")
        subprocess.run(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", path], check=False, timeout=60)


def make_tts(backend="console", client=None, log=print, voice="", cache_dir="~/.cache/cobot2_tts", **kwargs):
    if backend == "console":
        return ConsoleTTS(log=log)
    if backend in ("edge", "auto"):
        try:
            return EdgeTTS(voice=voice, cache_dir=cache_dir, log=log)
        except ImportError as e:
            if backend == "edge":
                raise ValueError(f"edge TTS 에는 edge-tts 가 필요합니다 (pip install edge-tts): {e}") from e
            log(f"[TTS] edge-tts 없음 → console: {e}")
            return ConsoleTTS(log=log)
    if backend == "openai":
        if client is None:
            raise ValueError("openai TTS 에는 OpenAI client 가 필요합니다.")
        if voice:
            kwargs.setdefault("voice", voice)
        return OpenAITTS(client, log=log, **kwargs)
    raise ValueError(f"알 수 없는 TTS 엔진: {backend} (console / edge / auto / openai)")


class SafeTTS(TTSBase):
    """TTS 가 실패해도 대화 흐름은 계속 가게 감싼다. 실패하면 로그로 대신 출력."""

    def __init__(self, inner, log=print):
        self.inner = inner
        self.log = log
        self.name = inner.name

    def speak(self, text):
        try:
            self.inner.speak(text)
        except Exception as e:
            self.log(f"[TTS 실패 → 로그로 대신] {type(e).__name__}: {e} / {text}")
