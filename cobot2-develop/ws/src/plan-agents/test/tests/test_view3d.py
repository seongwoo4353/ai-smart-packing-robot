"""3D 뷰어의 baseline · LLM 짝 맞추기."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import view3d  # noqa: E402


def _report(d: Path, name: str, mode: str, rounds=None):
    (d / name).mkdir(parents=True)
    r = {"mode": mode, "box_id": "2", "steps": [], "events": [], "judge": {"retries": 0}}
    if rounds:
        r["rounds"] = rounds
    (d / name / "report.json").write_text(json.dumps(r), encoding="utf-8")


def test_case_key():
    assert view3d.case_key("03_s4_pepero2_jelly2_llm") == "03_s4_pepero2_jelly2"
    assert view3d.case_key("03_s4_pepero2_jelly2_baseline") == "03_s4_pepero2_jelly2"


def test_pair_up_matches_modes_and_rounds(tmp_path):
    _report(tmp_path, "00_s1_four_baseline", "baseline")
    _report(tmp_path, "00_s1_four_llm", "llm")
    two = [{"box_id": "2", "steps": []}, {"box_id": "1", "steps": []}]
    _report(tmp_path, "04_s5_too_many_baseline", "baseline", two)
    _report(tmp_path, "04_s5_too_many_llm", "llm", two)
    _report(tmp_path, "05_s1_four_baseline", "baseline")           # llm 아직 안 돎 (끊긴 평가)
    reps = [c for p in view3d.collect([str(tmp_path)]) for c in view3d.load(p)]
    pairs = view3d.pair_up(reps)
    assert [q["key"] for q in pairs] == ["00_s1_four", "04_s5_too_many · 상자 1/2", "04_s5_too_many · 상자 2/2", "05_s1_four"]
    for q in pairs[:3]:
        assert reps[q["baseline"]]["mode"] == "baseline" and reps[q["llm"]]["mode"] == "llm"
    assert "llm" not in pairs[3]


def test_html_has_pairs(tmp_path, monkeypatch):
    _report(tmp_path, "00_s1_four_baseline", "baseline")
    _report(tmp_path, "00_s1_four_llm", "llm")
    out = tmp_path / "v.html"
    monkeypatch.setattr(sys, "argv", ["view3d.py", str(tmp_path), "-o", str(out), "--compare"])
    view3d.main()
    html = out.read_text(encoding="utf-8")
    assert "/*__PAIRS__*/null" not in html and '"cmp"' in html and '"key": "00_s1_four"' in html
