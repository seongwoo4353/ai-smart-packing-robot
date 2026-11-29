"""TTS (Phase 1: 구성만).

엔진을 바꿔 끼울 수 있게 구조만 잡아 둔다.
- "console": 소리를 내지 않고 로그로만 출력 (기본값, 장치 · API 없이 동작)
- "openai" : OpenAI TTS API → 노트북 스피커로 재생 (모델 접근 권한 · 한국어 품질 확인 전, 미검증)
- 새 엔진은 TTSBase 를 상속해 speak() 만 구현하고 make_tts() 에 등록한다.
"""
import io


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


def make_tts(backend="console", client=None, log=print, **kwargs):
    if backend == "console":
        return ConsoleTTS(log=log)
    if backend == "openai":
        if client is None:
            raise ValueError("openai TTS 에는 OpenAI client 가 필요합니다.")
        return OpenAITTS(client, log=log, **kwargs)
    raise ValueError(f"알 수 없는 TTS 엔진: {backend} (console / openai)")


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
