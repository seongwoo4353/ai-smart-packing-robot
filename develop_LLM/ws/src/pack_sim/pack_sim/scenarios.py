"""가상 상황 모음 (설계 6장 S5 · 3장 사건). 구조 화면 데모 · 시험 · baseline vs LLM 비교가 같이 쓴다.

build(name, seed) → Scenario(world, catalog, order, boxes, box_at, place_errors)
값은 pack_sim/test/test_order.py · docs/실행/새구조_가상실행방법.md 2장과 같다.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from pack_core.orchestrator.conductor import Product
from pack_core.planning.bin_packing import Box
from pack_core.world.scene import Obj, Scene

from .world import Fault, SimWorld

CATALOG = {"OREO": Product((66.0, 52.0, 50.0), 150), "POCKY": Product((150.0, 70.0, 22.0), 80),
           "JELLY": Product((126.0, 31.0, 12.0), 60)}
BOXES = [Box("S", (220.0, 190.0, 90.0)), Box("L", (340.0, 250.0, 210.0))]
BOX_AT = (450.0, -100.0, 0.0)

# name: 화면 이름 · 고장 (kind, 물건, 값) · 놓기 어긋남 (dx, dy, dyaw) · 숨은 물건 · 데모용 가짜 LLM 답
SCENARIOS: dict[str, dict] = {
    "normal": {"name": "정상 주문 3개"},
    "moved": {"name": "집기 전에 물건이 밀림", "faults": [("move", "JELLY#1", {"dx": 12.0, "dy": -8.0, "at_time_s": 20.0})]},
    "gone_llm": {"name": "물건이 사라짐 → LLM 건너뛰기 → 재계획", "faults": [("remove", "JELLY#1", {"at_time_s": 20.0})],
                 "llm": "skip_item"},
    "push": {"name": "놓기 9 mm 어긋남 → 밀기", "place_errors": [(9.0, 0.0, 0.0)]},
    "repick": {"name": "놓기 35 mm · 17° 어긋남 → 다시 집기", "place_errors": [(35.0, 10.0, 0.3)]},
    "hidden": {"name": "포키 밑에 숨은 젤리", "hidden": True},
}


@dataclass
class Scenario:
    name: str
    world: SimWorld
    catalog: dict[str, Product]
    order: dict[str, int]
    boxes: list[Box] = field(default_factory=lambda: list(BOXES))
    box_at: tuple[float, float, float] = BOX_AT
    place_errors: list[tuple[float, float, float]] = field(default_factory=list)


def objects(case: dict) -> tuple[list[Obj], dict[str, int]]:
    oreo = Obj("OREO#1", (66.0, 52.0, 50.0), 0.0, 0.0, 0.2)
    if case.get("hidden"):
        objs = [oreo, Obj("POCKY#1", (150.0, 70.0, 22.0), 0.0, 180.0, 1.4, 12.0),
                Obj("JELLY#9", (126.0, 31.0, 12.0), 0.0, 180.0, 1.4)]
        return objs, {"OREO": 1, "POCKY": 1}
    objs = [oreo, Obj("POCKY#1", (150.0, 70.0, 22.0), 0.0, 180.0, 1.4),
            Obj("JELLY#1", (126.0, 31.0, 12.0), 160.0, 0.0, 0.0)]
    return objs, {"OREO": 1, "POCKY": 1, "JELLY": 1}


def build(name: str, seed: int = 1) -> Scenario:
    if name not in SCENARIOS:
        raise ValueError(f"모르는 상황: {name} ({' · '.join(SCENARIOS)})")
    case = SCENARIOS[name]
    objs, order = objects(case)
    faults = [Fault(kind, obj, **kw) for kind, obj, kw in case.get("faults", [])]
    world = SimWorld(Scene(0.0, objs), faults=faults, seed=seed)
    return Scenario(name, world, dict(CATALOG), order, place_errors=list(case.get("place_errors", [])))
