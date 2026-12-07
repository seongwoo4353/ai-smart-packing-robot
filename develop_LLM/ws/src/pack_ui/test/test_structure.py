"""구조 화면 데이터 (web/structure_data.js) = 설계 문서 1-2 구현 구조 · 세부 흐름도 복사본."""
from pathlib import Path

import pytest

from pack_ui import structure


def test_ids_have_impl_and_seven_subs():
    ids = structure.ids()
    assert {"impl", "sense", "perc", "wm", "plan", "packing", "mot", "orch"} <= set(ids)
    assert {"obsn", "orchn", "motn", "cplan", "cmot", "sim", "robot"} <= ids["impl"]
    assert {"appr", "commit", "cmd"} <= ids["mot"]


def test_same_ids_as_design_doc():
    doc = Path(__file__).parents[4] / "docs" / "설계" / "새구조_설계.html"
    if not doc.exists():
        pytest.skip("설계 문서 없음")
    assert structure.ids() == structure.ids(doc)
