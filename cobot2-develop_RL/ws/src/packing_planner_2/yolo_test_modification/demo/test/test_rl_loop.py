"""로봇 강화학습 루프 · 점수 기록 · 갱신 시험. 로봇 없이 (ROS 환경에서: rclpy · packing_interfaces 필요)."""
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("rclpy")
pytest.importorskip("packing_interfaces.msg")
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / "ws/src/packing_planner"), str(HERE.parents[1] / "ws/src/packing_planner/test")]
import epoch_view                                                                     # noqa: E402
import yolo_final_loop as loop                                                        # noqa: E402
from test_phase2_loop import BOXES, PRODUCTS, SCENE, cfg                               # noqa: E402,F401
from dataclasses import replace                                                        # noqa: E402
from packing_planner.planner import plan_in_boxes                                      # noqa: E402


def run(*args):
    out = subprocess.run([sys.executable, str(HERE / "real_rl_update.py"), *map(str, args)], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout.strip().splitlines()[-1])


def make(cfg, folder, outcomes, greedy=False, **extra):
    known = set(Path(folder).glob("ep_*.pt"))
    r = plan_in_boxes({"P002": 1, "P003": 1}, SCENE, PRODUCTS, BOXES, replace(cfg, ppo_learn_dir=str(folder), ppo_greedy=greedy))
    assert r.success and r.method == "ppo", r
    ep = (set(Path(folder).glob("ep_*.pt")) - known).pop()
    f = ep.with_suffix(".result")
    f.write_text(json.dumps({"outcomes": outcomes, **extra}))
    return ep, run("record", "--episode", ep, "--result", f)


OK = {"loaded": True}


def test_ten_epochs_failures_go_down(cfg, tmp_path):
    """성공 · 실패가 섞인 10번, 모두 실패한 10번 둘 다 실패한 선택의 확률이 오르지 않는다."""
    ckpt = Path(cfg.ppo_checkpoint)
    for outcomes in ([[OK, OK]] * 7 + [[OK, {"loaded": False, "grasp": "dropped"}], [{"loaded": False, "grasp": "missed"}],
                                       [{"loaded": False, "unseen": 1}]],
                     [[{"loaded": False, "grasp": g}] for g in ("missed", "dropped", None)] * 3):
        eps, scores = [], []
        for o in outcomes:
            ep, d = make(cfg, tmp_path, o)
            eps.append(ep)
            scores.append((d["reward"], any(d["failed"])))
            assert len(d["points"]) == len(o)
        assert all(s > 0 for s, bad in scores if not bad)                              # 실패 물건 점수(≤ -5)는 물건별로 확인 (에포크 점수는 합)
        u = run("update", "--checkpoint", ckpt, *eps)
        assert u["failed_steps"] > 0 and u["failed_up"] == 0, u
        assert len(u["best"]) == 1 or len(u["best"]) == 2
    data = torch.load(ckpt, weights_only=True)
    import re
    src = (HERE.parents[1] / "ws/src/packing_planner/packing_planner/phase2_reward.py").read_text()
    assert data["real_updates"] == 2 and data["reward"] == re.search(r'VERSION = "([^"]+)"', src).group(1)   # 갱신 스크립트가 쓰는 소스의 버전


def test_failed_item_gets_no_placement_points(cfg, tmp_path):
    _, good = make(cfg, tmp_path, [OK, OK])
    _, bad = make(cfg, tmp_path, [OK, {"loaded": False, "grasp": "missed"}])
    assert good["all_loaded"] and good["parts"][1]["final"] != 0
    assert bad["parts"][1]["place"] == 0 and bad["parts"][1]["final"] == 0 and bad["points"][1] == -15 and bad["reward"] == pytest.approx(bad["points"][0] - 15)


def test_order_that_fits_no_box_packs_most_and_penalizes_the_rest(cfg, tmp_path):
    """1호 상자만 있으면 오레오(222 mm)가 안 들어감 → 마이쮸만 계획 · 오레오는 못 담음 벌점 (-5), 학습 기록에 남음 (2026-12-02)."""
    from packing_planner import phase2_reward as points
    small = [b for b in BOXES if b.box_id == "B001"]
    r = plan_in_boxes({"P002": 1, "P003": 1}, SCENE, PRODUCTS, small, replace(cfg, ppo_learn_dir=str(tmp_path)))
    assert r.success and r.method == "ppo" and r.leftover == {"P002": 1} and [i.product_id for i in r.items] == ["P003"], r
    ep = sorted(Path(tmp_path).glob("ep_*.pt"))[-1]
    assert torch.load(ep, weights_only=True)["left"] == ["CAM-001"]
    f = ep.with_suffix(".result")
    f.write_text(json.dumps({"outcomes": [OK]}))
    d = run("record", "--episode", ep, "--result", f)
    assert d["left"] == 1 and not d["all_loaded"] and d["parts"][0]["final"] == 0
    assert d["reward"] == pytest.approx(d["points"][0] - points.LEFT)
    code = "import json, sys, real_rl_update as ru; s = ru.steps_of(__import__('pathlib').Path(sys.argv[1]))[0]; print(json.dumps(s[-1][-1]))"
    out = subprocess.run([sys.executable, "-c", code, str(ep)], capture_output=True, text=True, cwd=HERE)
    assert out.returncode == 0, out.stderr
    assert json.loads(out.stdout.strip().splitlines()[-1]) == pytest.approx((d["points"][0] - points.LEFT) / points.SCALE)


def test_completion_points_are_shared_by_loaded_items(cfg, tmp_path):
    _, d = make(cfg, tmp_path, [OK, OK])
    finals = [p["final"] for p in d["parts"]]
    assert finals[0] == finals[1] != 0                                                # v3: 마지막 물건에만 몰리지 않음


def test_external_failure_is_not_blamed_on_policy(cfg, tmp_path):
    """집기 실패 · 시뮬 고장 = 외부: 점수는 남지만 확률을 내리지 않고, 그 선택은 배우지 않는다."""
    ckpt = Path(cfg.ppo_checkpoint)
    ext, d = make(cfg, tmp_path, [OK, {"loaded": False, "grasp": "missed"}])
    assert d["points"][1] == -15 and d["parts"][1]["cause"] == "external"
    sim, d2 = make(cfg, tmp_path, [OK, {"loaded": False, "cause": "external", "faults": ["abort"]}])
    assert d2["parts"][1]["cause"] == "external" and d2["points"][1] <= -5
    own, d3 = make(cfg, tmp_path, [OK, {"loaded": False}])
    assert d3["parts"][1]["cause"] == "policy"
    code = "import json, sys, real_rl_update as ru; print(json.dumps([ru.steps_of(__import__('pathlib').Path(p))[1:3] for p in sys.argv[1:]]))"
    out = subprocess.run([sys.executable, "-c", code, str(ext), str(sim), str(own)], capture_output=True, text=True, cwd=HERE)
    assert out.returncode == 0, out.stderr                                           # 갱신 스크립트와 같은 소스로 (설치본과 섞이지 않게)
    assert json.loads(out.stdout.strip().splitlines()[-1]) == [[[False, False], 0.5], [[False, False], 0.0], [[False, True], 1.0]]
    u = run("update", "--checkpoint", ckpt, ext, sim, own)
    assert u["external"] == 2 and u["external_weight"] == [0.5, 0.0] and u["failed_steps"] == 1 and u["failed_up"] == 0, u


def test_entropy_weight_starts_high_and_decays():
    import real_rl_update as ru
    w = [ru.entropy_weight(n) for n in (0, 10, 20, 30, 100)]
    assert w[0] == w[1] == ru.ENTROPY_START and w[0] > w[2] > w[3] == w[4] == ru.ENTROPY_END


def test_update_reports_metrics(cfg, tmp_path):
    ckpt = Path(cfg.ppo_checkpoint)
    eps = [make(cfg, tmp_path, o)[0] for o in ([OK, OK], [OK, {"loaded": False}], [{"loaded": False, "grasp": "missed"}])]
    u = run("update", "--checkpoint", ckpt, *eps)
    assert u["items"] == 5 and u["policy_fail_rate"] == 0.2 and u["external_fail_rate"] == 0.2 and isinstance(u["place_points"], float)
    assert u["entropy_weight"] == 0.02                                               # 점수 규칙이 바뀐 뒤 첫 갱신
    u2 = run("update", "--checkpoint", ckpt, *[make(cfg, tmp_path, [OK, OK])[0]])
    assert torch.load(ckpt, weights_only=True)["score_updates"] == 2 and u2["entropy_weight"] == 0.02


def test_cv_fill_ignores_box_wall_and_noise():
    import numpy as np
    g = np.zeros((40, 30))
    g[10:20, 8:18] = 25.0                                                            # 물건 10 x 10 칸
    cv = g.copy()
    cv[0, :] = cv[:, -1] = 60.0                                                      # 상자 벽 테두리
    cv[30, 25] = 30.0                                                                # 점 하나 잡음
    assert int(epoch_view.filled(cv).sum()) == int(epoch_view.filled(g, opening=0).sum()) == 100


def test_cv_floor_cells_replace_plan_cells_when_applied(cfg, tmp_path):
    ep, a = make(cfg, tmp_path, [OK, OK], cv={"floor_cells": [0, 0], "iou": 1.0}, cv_apply=True)
    f = ep.with_suffix(".result")
    f.write_text(json.dumps({"outcomes": [OK, OK], "cv": {"floor_cells": [720, 0], "iou": 1.0}, "cv_apply": True}))
    b = run("record", "--episode", ep, "--result", f)
    # 5 mm 칸 720개 = 30 mm 칸 20개 = +20, 계획과 바닥 면적 차이 감점(foot_diff, 2026-12-02)은 따로 빠짐
    assert b["parts"][0]["place"] - a["parts"][0]["place"] == pytest.approx(20.0 - b["parts"][0]["foot_diff"] + a["parts"][0]["foot_diff"])
    assert b["parts"][0]["foot_diff"] == 5.0                                         # 계획보다 20칸 많음 → 최대 감점


def test_greedy_run_is_marked(cfg, tmp_path):
    _, d = make(cfg, tmp_path, [OK, OK], greedy=True)
    assert d["greedy"] is True and len(d["model"]) == 12 and d["objective"] == "floor_j4"


def test_cv_is_record_only_unless_applied(cfg, tmp_path):
    cv = {"floor_gain": [0.0, 0.0], "floor_cells": [0, 0], "iou": 0.5}
    _, a = make(cfg, tmp_path, [OK, OK], cv=cv, cv_apply=False)
    ep = sorted(Path(tmp_path).glob("ep_*.pt"))[-1]
    f = ep.with_suffix(".result")
    f.write_text(json.dumps({"outcomes": [OK, OK], "cv": cv, "cv_apply": True}))
    b = run("record", "--episode", ep, "--result", f)
    assert b["reward"] < a["reward"]


def test_tipped_items_on_table_are_external():
    """키 큰 물건을 집다가 넘어뜨림: 작업대에 남은 물건이 15도 넘게 기울었거나 옆으로 누우면 외부 원인 (2026-12-02)."""
    from packing_planner.phase2_reward import learn_weight
    up = {"product_id": "P004", "in_box": False, "tilt_deg": 0.0, "up_axis": "z"}
    assert loop.tipped([up]) == []
    assert loop.tipped([{**up, "tilt_deg": 42.8}]) == ["tipped"] == loop.tipped([{**up, "up_axis": "x"}])
    assert loop.tipped([{**up, "in_box": True, "tilt_deg": 23.3}]) == []                # 상자 안 기울기는 평평 점수로
    assert learn_weight({"loaded": False, "unseen": 1, "cause": "external", "faults": ["tipped"]}) == 0.3


def test_grasp_failure_type_from_sim_truth():
    """시뮬 정답으로 실패 종류: 제자리 = 못 잡음, 기울어짐 = 넘어뜨림, 옮겨짐 = 놓침, 상자 안 = CV 가 못 봄 (2026-12-02)."""
    start = [{"product_id": "P007", "base_mm": [600.0, -200.0, 95.0], "in_box": False, "tilt_deg": 0.0, "up_axis": "z"}]
    same = [{**start[0], "base_mm": [605.0, -198.0, 95.0]}]
    assert loop.truth_grasp("P007", start, same) == ("missed", [])
    assert loop.truth_grasp("P007", start, [{**same[0], "up_axis": "x"}]) == ("dropped", ["tipped"])
    assert loop.truth_grasp("P007", start, [{**start[0], "base_mm": [520.0, 60.0, 24.0]}]) == ("dropped", [])
    assert loop.truth_grasp("P007", start, [{**start[0], "in_box": True}]) == (None, ["cv_miss"])
    from packing_planner.phase2_reward import learn_weight
    assert learn_weight({"loaded": False, "unseen": 1, "cause": "external", "faults": ["cv_miss"]}) == 0.0


def test_code_id_ignores_comments(tmp_path, monkeypatch):
    """학습 코드 번호는 주석 · 설명글로는 안 바뀌고 내용이 바뀌면 바뀐다 (2026-12-02)."""
    f = tmp_path / "r.py"
    y = tmp_path / "c.yaml"
    f.write_text('"""설명"""\nX = 1  # 주석\n')
    y.write_text("a: 1  # 주석\n")
    monkeypatch.setattr(loop, "ROOT", tmp_path)
    monkeypatch.setattr(loop, "LEARN_FILES", ("r.py", "c.yaml"))
    base = loop.code_id()
    f.write_text('"""다른 설명"""\n# 새 주석\nX = 1\n')
    y.write_text("# 위 주석\na: 1\n")
    assert loop.code_id() == base
    f.write_text("X = 2\n")
    assert loop.code_id() != base


def test_pair_report_judges_with_two_standard_errors(capsys):
    import status
    rows = [{"eval": e, "combo_index": k, "combo": f"c{k}", "reward": r, "loaded": 1, "settings": {"cv": "truth"}}
            for e, rs in (("a", [10, 20, 30, 40]), ("b", [40, 50, 60, 70])) for k, r in enumerate(rs)]
    status.pair_report(rows)
    assert "개선" in capsys.readouterr().out
    rows2 = [dict(r, settings={"cv": "yolo"}) if r["eval"] == "b" else r for r in rows]
    status.pair_report(rows2)
    assert "설정이 달라" in capsys.readouterr().out


def test_fault_during_placement_trains_placement_too(cfg, tmp_path):
    """멈춤이 놓는 단계에서 났으면(at_place) 자리도 배움, 집는 단계면 순서만 (2026-12-02)."""
    early, _ = make(cfg, tmp_path, [OK, {"loaded": False, "cause": "external", "faults": ["abort"], "stopped": True}])
    late, _ = make(cfg, tmp_path, [OK, {"loaded": False, "cause": "external", "faults": ["abort"], "stopped": True, "at_place": True}])
    code = "import json, sys, real_rl_update as ru; print(json.dumps([ru.steps_of(__import__('pathlib').Path(p))[3]['order_only'] for p in sys.argv[1:]]))"
    out = subprocess.run([sys.executable, "-c", code, str(early), str(late)], capture_output=True, text=True, cwd=HERE)
    assert out.returncode == 0, out.stderr
    assert json.loads(out.stdout.strip().splitlines()[-1]) == [True, False]


def test_code_number_covers_control_and_sim():
    files = " ".join(loop.LEARN_FILES)
    for name in ("pack_plan.py", "motion_steps.py", "world.py", "faults.py", "sim_node.py", "robot_sim.yaml", "phase2_reward.py"):
        assert name in files


def test_skipped_items_become_per_item_outcomes():
    """건너뛰기: ITEM_LOADED · ITEM_SKIPPED · ITEM_NOT_TRIED 알림 순서 → 물건별 결과 (2026-12-02)."""
    plan = {"items": [{"product_id": "P006"}, {"product_id": "P001"}, {"product_id": "P003"}]}

    class O:
        sim = False
    out = loop.skipped_outcomes(plan, ["BOX_SELECTED", "ITEM_SKIPPED", "ITEM_LOADED", "ITEM_NOT_TRIED"], [], {}, O())
    assert out[0]["loaded"] is False and out[0]["cause"] == "external" and out[0]["grasp"] == "missed"
    assert out[1] == {"loaded": True, "stuck_s": None} or out[1]["loaded"] is True
    assert out[2]["faults"] == ["skipped"]
    from packing_planner.phase2_reward import learn_weight
    assert learn_weight(out[2]) == 0.0


def test_scene_checks():
    o = {"class_name": "OREO_original", "position_m": [0.69, -0.157, 0.06], "quat_xyzw": [0, 0, 0, 1]}
    m = {"class_name": "jelly_red", "position_m": [0.58, -0.17, 0.04], "quat_xyzw": [0, 0, 0, 1]}
    assert "너무 멂" in loop.scene_problems([o, m], {"오레오": 1, "마이쮸": 1})[0]
    near = {**o, "position_m": [0.60, -0.157, 0.06]}
    assert not loop.scene_problems([near, m], {"오레오": 1, "마이쮸": 1})
    assert "조합과 다름" in loop.scene_problems([near], {"오레오": 1, "마이쮸": 1})[0]
    turned = {**near, "quat_xyzw": [0, 0, math.sin(math.radians(15)), math.cos(math.radians(15))]}
    assert not loop.scene_shift([near, m], [m, near]) and loop.scene_shift([near, m], [turned, m])
    assert loop.parse_combos("오레오:1,마이쮸:1 / 마이쮸:2") == [{"오레오": 1, "마이쮸": 1}, {"마이쮸": 2}]


def test_outcomes():
    c = {"unseen": 0, "stop": 0}
    assert loop.outcomes_of(["a", "b"], 2, "ORDER_DONE", (None, 0), c) == [{"loaded": True}, {"loaded": True, "stuck_s": 0}]
    o = loop.outcomes_of(["a", "b", "c"], 1, "VERIFY_RETRY_EXCEEDED", ("dropped", 3), c)
    assert len(o) == 2 and o[1] == {"loaded": False, "grasp": "dropped", "stuck_s": 3}
    for k in (1, 2, 3):
        o = loop.outcomes_of(["a"], 0, "VERIFY_FAILED", (None, 0), c)
        assert o[0]["unseen"] == 1 and o[0]["forced"] == (k >= 3)
    for k in (1, 2):
        o = loop.outcomes_of(["a"], 0, "ORDER_CANCELLED", (None, 0), c)
        assert o[0]["stopped"] and o[0]["forced"] == (k >= 2)


def test_plan_and_result_pictures(tmp_path):
    plan = {"box_id": "B002", "inner": [260, 170, 150], "items": [{"corner": [5, 5, 0], "size": [222, 52, 52]}]}
    epoch_view.save_plan(tmp_path, plan)
    g = epoch_view.plan_grid(plan["items"], plan["inner"])
    data = {"height_mm": [[float(v) for v in r] for r in g], "flat": True}
    out = epoch_view.save_final(tmp_path, plan, data, 1)
    assert out["iou"] == 1.0 and out["cv_cells"] == out["plan_cells"]
    data["height_mm"] = [[0.0] * g.shape[1] for _ in range(g.shape[0])]
    assert epoch_view.save_final(tmp_path, plan, data, 1)["iou"] == 0.0
    for n in ("plan.json", "plan.png", "final.json", "final.png", "compare.json", "compare.png"):
        assert (tmp_path / n).stat().st_size > 0


def test_grasp_guess_from_camera():
    o = {"class_name": "OREO_original", "position_m": [0.60, -0.157, 0.06], "quat_xyzw": [0, 0, 0, 1]}
    moved = {**o, "position_m": [0.63, -0.157, 0.06]}
    assert loop.guess_grasp("OREO_original", [o], [o]) == "missed"
    assert loop.guess_grasp("OREO_original", [o], [moved]) == "dropped"
    assert loop.guess_grasp("OREO_original", [o], []) == "dropped"
    assert loop.guess_grasp("jelly_red", [o], [o]) is None


def test_ask_result_uses_guess_only_on_enter(monkeypatch):
    for typed, want in ((["", ""], ("missed", 2.4)), (["2", "1"], ("dropped", 1.0)), (["0", "0"], (None, 0.0))):
        answers = iter(typed)
        monkeypatch.setattr("builtins.input", lambda *_: next(answers))
        assert loop.ask_result("VERIFY_RETRY_EXCEEDED", True, "missed", 2.4) == want


def test_code_and_model_ids():
    assert len(loop.code_id()) == 12 and loop.code_id() == loop.code_id()


# ---------------------------------------------------------------- 조합 · DB · 지난 기록
def test_combos_change_and_eval_is_held_out():
    import combos
    every = combos.all_combos(list(combos.PID)[:3], 3)
    train, held = combos.split(every, 1)
    assert held and not [c for c in held if c in train] and len(train) + len(held) == len(every)
    assert len({json.dumps(c, sort_keys=True) for c in train[:10]}) == 10            # 10 에포크가 모두 다른 조합
    assert all(a != b for a, b in zip(train, train[1:]))
    assert combos.split(every, 1) == (train, held) and combos.split(every, 2)[0] != train
    assert all(sum(c.values()) > 1 for c in held) and all(c.get("마이쮸", 0) <= 3 and c.get("오레오", 0) <= 2 for c in every)


def test_combos_drop_what_cannot_be_packed():
    import combos
    good = combos.packable([{"오레오": 1}, {"오레오": 1, "마이쮸": 1}, {"오레오": 2, "마이쮸": 1, "빼빼로": 2}])
    assert {"오레오": 1} in good and {"오레오": 1, "마이쮸": 1} in good


def test_combos_default_phase2_products_two_to_five_items():
    import combos
    every = combos.all_combos(list(combos.PID), 5, 2)
    sizes = {sum(c.values()) for c in every}
    assert sizes == {2, 3, 4, 5}                                                     # 1개짜리 없음
    assert {n for c in every for n in c} == set(combos.PID)                          # Phase 2 7종 모두
    assert loop.PRODUCTS == "all"
    train, held = combos.split(every, 1)
    assert held and all(sum(c.values()) >= 2 for c in train + held)


def test_combos_one_of_each_product_by_default():
    """DB 상품 7종이 각 1개씩만 있음 (2026-12-02): 같은 상품을 여러 개 담는 조합은 만들지 않는다."""
    import combos
    every = combos.all_combos(list(combos.PID), 5, 2, 1)
    assert every and all(max(c.values()) == 1 for c in every) and len(every) == 21 + 35 + 35 + 21
    assert combos.cache_file(list(combos.PID), 2, 5, 1) != combos.cache_file(list(combos.PID), 2, 5)
    assert '"--max-each", type=int, default=1' in Path(loop.__file__).read_text()          # 루프 기본도 1개씩


def test_combos_cache_name_depends_on_setting():
    import combos
    names = list(combos.PID)
    a = combos.cache_file(names, 2, 5)
    assert a == combos.cache_file(names, 2, 5) and a.parent.name == "combos_cache"
    assert a != combos.cache_file(names, 1, 5) and a != combos.cache_file(names[:3], 2, 5)


class FakeCursor(list):
    def sort(self, key, way):
        return FakeCursor(sorted(self, key=lambda d: d.get(key) or "", reverse=way < 0))

    def limit(self, n):
        return FakeCursor(self[:n])


class FakeCollection:
    def __init__(self):
        self.docs, self.broken = {}, False

    def replace_one(self, q, doc, upsert):
        if self.broken:
            raise ConnectionError
        self.docs[q["_id"]] = dict(doc)

    def update_many(self, q, change):
        for i in q["_id"]["$in"]:
            if i in self.docs:
                self.docs[i].update(change["$set"])

    def find(self, q, _fields=None):
        return FakeCursor(d for d in self.docs.values() if all(d.get(k) == v for k, v in q.items()))


class FakeDB(dict):
    def __missing__(self, k):
        self[k] = FakeCollection()
        return self[k]


def rec_of(d, combo="오레오 1개 + 마이쮸 1개"):
    return {**d, "combo": combo, "end": "ORDER_DONE", "loaded": 2, "eval": ""}


def test_db_saves_reads_back_and_learns(cfg, tmp_path):
    """저장 → 갱신 표시 → 다음 학습에 꺼내 씀. 같은 에포크는 한 번만, 다른 구분(real)은 섞이지 않음."""
    import rl_db
    from packing_planner.phase2_reward import VERSION
    db, ckpt = FakeDB(), Path(cfg.ppo_checkpoint)
    runs = tmp_path / "runs"
    # 정책 탓 실패 2개 (집기 실패는 외부라 실패 기억에 안 들어감, 2026-12-02)
    first = [make(cfg, tmp_path, o) for o in ([OK, OK], [OK, {"loaded": False}], [{"loaded": False, "unseen": 1}])]
    for ep, d in first:
        assert rl_db.save_episode(db, rec_of(d), ep, "mujoco", runs) and rl_db.save_episode(db, rec_of(d), ep, "mujoco", runs)
    assert len(db[rl_db.EPISODE].docs) == 3
    assert rl_db.past_episodes(db, "mujoco", "floor_j4", VERSION, runs) == []      # 아직 학습에 안 씀
    before = rl_db.sha(ckpt)
    u = run("update", "--checkpoint", ckpt, "--past", "--", *[e for e, _ in first])
    assert u["past"] == 0 and rl_db.save_update(db, u, [e for e, _ in first], ckpt, before, "mujoco", runs)
    past = rl_db.past_episodes(db, "mujoco", "floor_j4", VERSION, runs)
    assert len(past) == 3 and all(p.with_suffix(".json").is_file() for p in past)
    assert past[0].read_bytes() in [e.read_bytes() for e, _ in first]
    assert rl_db.past_episodes(db, "real", "floor_j4", VERSION, runs) == []
    assert rl_db.past_episodes(db, "mujoco", "j1234", VERSION, runs) == []
    ep, _ = make(cfg, tmp_path, [OK, OK])
    u2 = run("update", "--checkpoint", ckpt, "--past", *past, "--", ep)
    assert u2["past"] == 3 and u2["past_failed"] == 2
    doc = next(iter(db[rl_db.UPDATE].docs.values()))
    assert doc["model_before"] == before and doc["model_after"] != before


def test_db_down_keeps_records_and_uploads_later(cfg, tmp_path):
    import rl_db
    runs = tmp_path / "runs"
    ep, d = make(cfg, tmp_path, [OK, OK])
    assert not rl_db.save_episode(None, rec_of(d), ep, "mujoco", runs)
    assert not rl_db.save_update(None, {"episodes": 1}, [ep], Path(cfg.ppo_checkpoint), "abc", "mujoco", runs)
    db = FakeDB()
    db[rl_db.EPISODE].broken = True
    assert rl_db.sync(db, runs)[1] == 1                                              # 에포크는 아직 못 올림, 갱신은 올림
    db[rl_db.EPISODE].broken = False
    assert rl_db.sync(db, runs) == (1, 0) and len(db[rl_db.EPISODE].docs) == 1 and len(db[rl_db.UPDATE].docs) == 1


def test_db_never_touches_team_collections():
    import rl_db
    text = (HERE / "rl_db.py").read_text()
    assert {rl_db.EPISODE, rl_db.UPDATE} == {"RLEpisode", "RLUpdate"}
    assert "delete" not in text and "drop(" not in text


def test_prune_keeps_recent_pictures_only(tmp_path):
    import os
    for k in range(6):
        p = tmp_path / f"{k}.jpg"
        p.write_text("x")
        os.utime(p, (k, k))
    (tmp_path / "box.json").write_text("{}")
    loop.prune(tmp_path, "*.jpg", 2)
    assert sorted(p.name for p in tmp_path.iterdir()) == ["4.jpg", "5.jpg", "box.json"]
    loop.prune(tmp_path / "없음", "*.jpg", 2)
