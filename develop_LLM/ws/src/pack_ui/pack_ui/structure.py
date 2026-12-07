"""구조 화면 데이터(web/structure_data.js)의 칸 id 를 읽는다 (매핑 · 시험용).

설계 문서(docs/설계/새구조_설계.html)를 주면 같은 방식으로 원본의 id 를 읽는다 → 복사본이 원본과 같은지 시험.
블록 = 'const IMPL = {' · 'SUB.<key> = {' 로 시작해서 '};' 로 끝나는 줄 묶음.
"""
from __future__ import annotations

import re
from pathlib import Path

DATA = Path(__file__).resolve().parent / "web" / "structure_data.js"
SUB_KEYS = ("sense", "perc", "wm", "plan", "packing", "mot", "orch")
_ID = re.compile(r"\{id: '(\w+)'")


def _blocks(text: str) -> dict[str, str]:
    lines = text.split("\n")
    heads = {"impl": "const IMPL = {", **{k: f"SUB.{k} = {{" for k in SUB_KEYS}}
    out = {}
    for key, head in heads.items():
        try:
            a = next(i for i, ln in enumerate(lines) if ln.startswith(head))
        except StopIteration:
            continue
        b = next(i for i in range(a + 1, len(lines)) if lines[i].startswith("};"))
        out[key] = "\n".join(lines[a:b + 1])
    return out


def ids(path: Path | str | None = None) -> dict[str, set[str]]:
    text = Path(path or DATA).read_text(encoding="utf-8")
    return {k: set(_ID.findall(v)) for k, v in _blocks(text).items()}
