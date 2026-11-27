"""테스트 문장 세트로 해석 정확도를 잰다.

  ros2 run voice_processing voice_order_eval --data <jsonl>
  (소스에서) python3 -m voice_processing.voice_order_eval --data test_data/phase1_orders.jsonl

비교: order_status · mode · items 는 정확히 일치해야 통과.
- order_status 가 ok 가 아니면 mode · items 는 비교하지 않는다.
"""
import argparse
import json
import os

from openai import OpenAI

from voice_processing.config import DEFAULT_ITEM_NAMES, DEFAULT_LLM_MODEL, load_api_key
from voice_processing.interpret import interpret
from voice_processing.order_parser import OrderParser

DATA_NAME = "phase1_orders.jsonl"


def default_data_path():
    """소스 트리(<pkg>/test_data) → colcon 설치(share/voice_processing/test_data) 순서로 찾는다."""
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "test_data", DATA_NAME)
    if os.path.isfile(here):
        return here
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("voice_processing"), "test_data", DATA_NAME)
    except Exception:
        return here


def _items_key(items):
    return sorted((it["name"], it["count"]) for it in items)


def compare(expected, got):
    """틀린 필드 이름 목록. 비어 있으면 통과."""
    wrong = []
    if expected["order_status"] != got["order_status"]:
        return ["order_status"]
    if expected["order_status"] == "ok":
        if expected["mode"] != got["mode"]:
            wrong.append("mode")
        if _items_key(expected["items"]) != _items_key(got["items"]):
            wrong.append("items")
    return wrong


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=None, help="평가 문장 jsonl (기본: 패키지 test_data)")
    ap.add_argument("--llm-model", default=DEFAULT_LLM_MODEL)
    ap.add_argument("--items", nargs="+", default=DEFAULT_ITEM_NAMES)
    args = ap.parse_args()

    args.data = args.data or default_data_path()
    rows = [json.loads(line) for line in open(args.data, encoding="utf-8") if line.strip()]
    parser = OrderParser(OpenAI(api_key=load_api_key()), item_names=args.items, model=args.llm_model)

    passed = 0
    for r in rows:
        got = interpret(r["text"], parser)
        wrong = compare(r["expected"], got)
        passed += not wrong
        mark = "OK  " if not wrong else "FAIL"
        detail = "" if not wrong else (
            f"  틀린 곳={wrong} 기대={json.dumps({k: r['expected'][k] for k in ('order_status', 'mode', 'items')}, ensure_ascii=False)}"
            f" 결과={json.dumps({k: got.get(k) for k in ('order_status', 'mode', 'items')}, ensure_ascii=False)}")
        print(f"{mark} {r['id']} {r['text']}{detail}")
    print(f"\n정확도: {passed}/{len(rows)} = {passed / len(rows) * 100:.1f}%  (LLM={args.llm_model})")


if __name__ == "__main__":
    main()
