"""말이 끝날 때까지 녹음하는 에너지 기반 VAD 녹음기.

기존 stt.py 는 5초 고정 녹음이라 짧은 명령은 기다려야 하고 긴 명령은 잘린다.
여기서는 주변 소음 크기를 먼저 재고, 그보다 큰 소리가 나면 녹음을 시작해
일정 시간 조용하면 멈춘다. (torch 없이 동작하는 기초 버전, 추후 Silero VAD 교체 가능)
"""
from collections import deque
from dataclasses import dataclass
import time

import numpy as np
import sounddevice as sd

from voice_processing.audio_device import resolve_input_device


@dataclass
class VadConfig:
    samplerate: int = 16000
    frame_ms: int = 30            # 프레임 길이
    warmup_sec: float = 0.3       # 스트림 열린 직전 무음 구간 버림 (소음이 낮게 측정되는 것 방지)
    calibrate_sec: float = 0.5    # 시작 시 소음 측정 시간
    threshold_ratio: float = 3.0  # 소음 RMS 의 몇 배부터 '말'로 볼지
    min_threshold: float = 300.0  # int16 RMS 최소 기준 (너무 조용한 방 대비)
    start_timeout_sec: float = 8.0   # 이 시간 안에 말이 없으면 포기
    end_silence_sec: float = 0.8     # 이만큼 조용하면 말이 끝난 것으로 판단
    max_record_sec: float = 15.0     # 최대 녹음 길이
    pre_roll_sec: float = 0.3        # 말 시작 직전 소리도 포함


def _rms(frame):
    x = frame.astype(np.float32)
    return float(np.sqrt(np.mean(x * x))) if x.size else 0.0


class VadRecorder:
    def __init__(self, config: VadConfig = None, device=None, log=print):
        self.cfg = config or VadConfig()
        self.device = device if device is not None else resolve_input_device()
        self.log = log

    def record(self):
        """말 한 마디를 녹음해 int16 numpy 배열로 돌려준다. 말이 없으면 None."""
        cfg = self.cfg
        frame_len = int(cfg.samplerate * cfg.frame_ms / 1000)
        frame_sec = cfg.frame_ms / 1000.0
        pre_roll = deque(maxlen=max(1, int(cfg.pre_roll_sec / frame_sec)))

        with sd.InputStream(
            samplerate=cfg.samplerate, channels=1, dtype="int16",
            blocksize=frame_len, device=self.device,
        ) as stream:
            # 0) 스트림 시작 직후 프레임은 0에 가까워 버린다
            for _ in range(int(cfg.warmup_sec / frame_sec)):
                stream.read(frame_len)

            # 1) 주변 소음 측정
            noise = []
            for _ in range(max(1, int(cfg.calibrate_sec / frame_sec))):
                frame, _ = stream.read(frame_len)
                noise.append(_rms(frame.flatten()))
            threshold = max(cfg.min_threshold, float(np.median(noise)) * cfg.threshold_ratio)
            self.log(f"[VAD] 소음 RMS={np.median(noise):.0f}, 기준={threshold:.0f} → 말씀하세요")

            # 2) 말 시작 대기
            voiced = []
            t0 = time.monotonic()
            while True:
                frame, _ = stream.read(frame_len)
                frame = frame.flatten()
                if _rms(frame) > threshold:
                    voiced.extend(pre_roll)
                    voiced.append(frame)
                    break
                pre_roll.append(frame)
                if time.monotonic() - t0 > cfg.start_timeout_sec:
                    self.log("[VAD] 시간 안에 말이 없어 종료")
                    return None

            # 3) 말 끝날 때까지 녹음
            silence = 0.0
            total = len(voiced) * frame_sec
            while total < cfg.max_record_sec:
                frame, _ = stream.read(frame_len)
                frame = frame.flatten()
                voiced.append(frame)
                total += frame_sec
                silence = silence + frame_sec if _rms(frame) <= threshold else 0.0
                if silence >= cfg.end_silence_sec:
                    break

        audio = np.concatenate(voiced)
        self.log(f"[VAD] 녹음 완료: {len(audio) / cfg.samplerate:.1f}초")
        return audio
