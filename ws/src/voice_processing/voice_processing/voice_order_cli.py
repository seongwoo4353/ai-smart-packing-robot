"""ROS 없이 음성 주문 파이프라인을 시험하는 CLI.

  ros2 run voice_processing voice_order_cli                 # 노트북 마이크로 한 번 듣기
  ros2 run voice_processing voice_order_cli --text "계란 두 개 포장해 줘"   # STT 건너뛰고 LLM만
  ros2 run voice_processing voice_order_cli --loop          # 반복 (Ctrl+C 종료)
"""
import argparse
import datetime
import json

from openai import OpenAI

from voice_processing.config import (
    DEFAULT_ITEM_NAMES, DEFAULT_LLM_MODEL, DEFAULT_STT_MODEL, load_api_key,
)
from voice_processing.interpret import interpret
from voice_processing.order_parser import OrderParser
from voice_processing.speech_to_text import SpeechToText
from voice_processing.vad_recorder import VadRecorder


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--text", help="STT 대신 이 문장을 바로 분석")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--stt-model", default=DEFAULT_STT_MODEL)
    ap.add_argument("--llm-model", default=DEFAULT_LLM_MODEL)
    ap.add_argument("--items", nargs="+", default=DEFAULT_ITEM_NAMES)
    args = ap.parse_args()

    client = OpenAI(api_key=load_api_key())
    parser = OrderParser(client, item_names=args.items, model=args.llm_model)
    seq = 0

    def run_once(text):
        nonlocal seq
        seq += 1
        run_id = f"{datetime.date.today().isoformat()}_{seq:03d}"
        print(json.dumps(interpret(text, parser, run_id), ensure_ascii=False, indent=2))

    if args.text:
        run_once(args.text)
        return

    stt = SpeechToText(client, model=args.stt_model, item_names=args.items)
    recorder = VadRecorder()
    try:
        while True:
            audio = recorder.record()
            if audio is not None:
                text = stt.transcribe(audio)
                print(f"STT: {text}")
                run_once(text)
            if not args.loop:
                break
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
