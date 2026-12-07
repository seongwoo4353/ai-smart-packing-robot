"""조합 → 사람이 말할 법한 주문 문장 (2026-12-02). 같은 조합 · 같은 씨앗이면 같은 문장.

말투 · 수 읽기 · 이어 말하기를 섞어 STT 와 해석이 여러 표현을 겪게 한다.
"""
import random

# 한국어 수 읽기 (개수 앞: 한 개 · 두 개 / 단독: 하나 · 둘)
COUNT_WORDS = {1: ("한 개", "하나", "1개"), 2: ("두 개", "둘", "2개"), 3: ("세 개", "셋", "3개"),
               4: ("네 개", "넷", "4개"), 5: ("다섯 개", "다섯", "5개")}
JOIN = ("랑 ", "하고 ", ", ", " 그리고 ")
END = ("포장해 줘", "포장해 주세요", "상자에 담아 줘", "담아 주세요", "적재해 줘", "넣어 줘")
START = ("", "", "", "음 ", "저기 ", "")


def phrase(name, count, rng):
    return f"{name} {rng.choice(COUNT_WORDS[count])}"


def utterance(combo, seed=0, variant=0):
    """combo: {"오레오": 2, "마이쮸": 1} → "오레오 두 개랑 마이쮸 하나 포장해 줘". variant: 다시 말할 때 다른 표현."""
    rng = random.Random(f"{sorted(combo.items())}|{seed}|{variant}")
    names = list(combo)
    rng.shuffle(names)
    parts = [phrase(n, combo[n], rng) for n in names]
    text = parts[0]
    for p in parts[1:]:
        text += rng.choice(JOIN) + p
    return f"{rng.choice(START)}{text} {rng.choice(END)}".strip()


def same_order(items, combo):
    """해석된 items([{"name", "count"}]) 가 조합과 같은지."""
    got = {}
    for it in items or []:
        got[it["name"]] = got.get(it["name"], 0) + int(it["count"])
    return got == {k: int(v) for k, v in combo.items()}
