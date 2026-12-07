"""⓪ 저장된 답 (§10.2 ⓪). 같은 주문(상품별 개수)이 다시 오면 계산하지 않는다.

키 = (상품별 개수 · 크기 · 온도 · 무게 · 귀중품 · 형태, 포장 조건, 상자 목록, 측정 여유, 세우기 허용).
값 = 상자마다 (상품, 자리, 자세) 목록. 꺼낼 때 지금 물건의 instance_id 로 다시 붙이고 verify 로 다시 검사한다.
지금은 JSON 파일. 나중에 MongoDB PlanCache 컬렉션으로 바꿀 때는 get / put 두 함수만 바꾸면 된다.
"""
from __future__ import annotations

import hashlib
import json
from collections import Counter
from pathlib import Path

from core.bin_packing import Item, Placement

DEFAULT_PATH = Path.home() / ".cache" / "cobot2_fastpack" / "plan_cache.json"


def cache_key(items: list[Item], rules: dict, boxes, tol: float, hm: float, tipping: bool) -> str:
    cnt = Counter((it.product_id, it.dims_mm, it.temperature, it.weight_g, it.is_valuable, it.shape, it.is_icepack)
                  for it in items)
    raw = json.dumps({"items": sorted([list(k) + [v] for k, v in cnt.items()], key=str),
                      "rules": sorted((k, str(v)) for k, v in rules.items()),
                      "boxes": [(b.box_id, list(b.inner)) for b in boxes],
                      "tol": tol, "hm": hm, "tip": tipping}, ensure_ascii=False, default=list)
    return hashlib.sha1(raw.encode()).hexdigest()


def dump_boxes(boxes_out: list[tuple[str, list[Placement]]]) -> list:
    return [{"box_id": bid, "pls": [{"pid": p.item.product_id, "pos": list(p.pos_mm), "axes": list(p.axes)}
                                    for p in pls]} for bid, pls in boxes_out]


def load_boxes(saved: list, items: list[Item]):
    """저장된 (상품, 자리) 를 지금 물건에 다시 붙임. 상품 수가 안 맞으면 None."""
    from .search import make_pl
    pool: dict[str, list[Item]] = {}
    for it in items:
        pool.setdefault(it.product_id, []).append(it)
    out = []
    for b in saved:
        pls = []
        for d in b["pls"]:
            if not pool.get(d["pid"]):
                return None
            pls.append(make_pl(pool[d["pid"]].pop(0), tuple(d["pos"]), tuple(d["axes"])))
        out.append((b["box_id"], pls))
    if any(pool.values()):
        return None
    return out


class FileCache:
    def __init__(self, path: Path | str = DEFAULT_PATH):
        self.path = Path(path)
        self.data = json.loads(self.path.read_text(encoding="utf-8")) if self.path.is_file() else {}

    def get(self, key: str):
        return self.data.get(key)

    def put(self, key: str, value) -> None:
        self.data[key] = value
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.data, ensure_ascii=False), encoding="utf-8")
