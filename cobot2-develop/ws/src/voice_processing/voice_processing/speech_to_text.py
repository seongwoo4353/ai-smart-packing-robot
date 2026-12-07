"""녹음된 오디오(int16 numpy) → 텍스트. OpenAI 전사 API 사용."""
import io

import scipy.io.wavfile as wav

from voice_processing.config import DEFAULT_STT_MODEL


# Whisper 는 소음 · 무음에서 학습 데이터(유튜브 자막)에 있던 문장을 지어내는 경우가 있다.
_HALLUCINATION_HINTS = ("자막", "시청해 주셔서", "시청해주셔서", "구독", "좋아요", "영상편집", "MBC", "KBS", "SBS")


def is_noise_text(text):
    """빈 문장이나 Whisper 가 지어낸 문장이면 True → LLM 에 보내지 않는다."""
    t = (text or "").strip()
    return not t or any(h in t for h in _HALLUCINATION_HINTS)


class SpeechToText:
    def __init__(self, client, model=DEFAULT_STT_MODEL, item_names=None, samplerate=16000):
        self.client = client
        self.model = model
        self.samplerate = samplerate
        # 물건 이름을 힌트로 주면 고유명사 인식률이 오른다.
        names = ", ".join(item_names or [])
        self.prompt = f"물건 포장 요청 문장입니다. 물건 이름 예: {names}." if names else None

    def transcribe(self, audio):
        buf = io.BytesIO()
        wav.write(buf, self.samplerate, audio)
        kwargs = {"model": self.model, "file": ("speech.wav", buf.getvalue()), "language": "ko"}
        if self.prompt:
            kwargs["prompt"] = self.prompt
        result = self.client.audio.transcriptions.create(**kwargs)
        return result.text.strip()
