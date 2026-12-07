"""강화학습(PPO) 계획 → 다시 적재 (담긴 물건 고정) · 시간 제한 · 기존 알고리즘으로 넘어가기 (2026-11-30). ROS 없이."""
import math
import time
from dataclasses import replace

import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("shapely")

from packing_planner.box_frame import box_poses_from_specs                     # noqa: E402
from packing_planner.grasp import SceneObj                                      # noqa: E402
from packing_planner.load_verify import unique_ids                              # noqa: E402
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths  # noqa: E402
from packing_planner.phase2_ppo import TwoPolicy                                # noqa: E402
from packing_planner.planner import PlannerConfig, plan_in_boxes, replan_remaining  # noqa: E402
from packing_planner.transforms import BoxPose                                  # noqa: E402

PRODUCTS, BOXES = load_product_seed(*seed_paths()), load_box_seed(seed_paths()[0])


@pytest.fixture
def cfg(tmp_path):
    torch.manual_seed(3)
    path = tmp_path / "ppo_5mm.pt"
    torch.save({"model": TwoPolicy().state_dict(), "grid_mm": 5}, path)
    c = PlannerConfig(mode="ppo", phase=2, ppo_checkpoint=str(path), box_poses=box_poses_from_specs(BOXES),
                      box_pose=BoxPose(0.28, 0.06, 0.0348, 0.0))
    return replace(c, motion=replace(c.motion, table_z_m=0.0348, enforce_negative_y=False),
                   gripper=replace(c.gripper, finger_clearance_mm=15.0, open_margin_mm=15.0))


def obj(iid, pid, x, y, deg=0.0):
    a = math.radians(deg)
    return SceneObj(iid, pid, 0.9, x / 1000, y / 1000, 0.05, a, (0.0, 0.0, 0.0), (0.0, 0.0, math.sin(a / 2), math.cos(a / 2)), "PR")


def overlap(a, b):
    return all(a.pos_mm[i] < b.hi(i) - 0.01 and b.pos_mm[i] < a.hi(i) - 0.01 for i in range(3))


SCENE = [obj("CAM-001", "P002", 588, -111), obj("CAM-002", "P003", 589, -202, 3)]     # 11-30 14:58 실물 좌표


def test_ppo_plans_real_products_in_time(cfg):
    t = time.monotonic()
    r = plan_in_boxes({"P002": 1, "P003": 1}, SCENE, PRODUCTS, BOXES, cfg)
    assert r.success and r.method == "ppo", r
    assert all(type(v) is float for i in r.items for v in (*i.placement.pos_mm, *i.placement.size_mm))   # ROS 메시지
    assert time.monotonic() - t < cfg.ppo_time_budget_s + 5


def test_reload_uses_ppo_and_keeps_loaded_item(cfg):
    """둘째가 안 담김 → 담긴 첫 물건은 그 자리, 남은 물건만 강화학습으로 다시."""
    first = plan_in_boxes({"P002": 1, "P003": 1}, SCENE, PRODUCTS, BOXES, cfg)
    placed, failed = first.items[0], first.items[1]
    seen = unique_ids([obj(placed.instance_id, failed.product_id, 575, -150, 10)], {placed.instance_id}, 2)
    r = replan_remaining(first, 1, "", "", seen, PRODUCTS, cfg)
    assert r.success and r.method == "ppo" and r.is_replan, r
    assert [i.instance_id for i in r.fixed_items] == [placed.instance_id]
    assert [i.product_id for i in r.items] == [failed.product_id]
    assert r.box.box_id == first.box.box_id and r.items[0].sequence == 2
    assert not overlap(r.items[0].placement, placed.placement)


def test_reload_twice_and_hidden_extra(cfg):
    first = plan_in_boxes({"P002": 1}, SCENE, PRODUCTS, BOXES, cfg)
    r = replan_remaining(first, 1, "", "", [obj("N-1", "P003", 589, -202)], PRODUCTS, cfg, extra_order={"P003": 1})
    assert r.success and len(r.fixed_items) == 1 and r.items[0].product_id == "P003"
    again = replan_remaining(r, 0, "", "", [obj("N-2", "P003", 560, -160)], PRODUCTS, cfg)
    assert again.success and [i.instance_id for i in again.fixed_items] == [first.items[0].instance_id]


def test_fallback_to_existing_algorithm(cfg):
    """시간 안에 못 찾거나 모델이 없으면 기존 알고리즘으로 계획하고 이유를 남긴다."""
    for c in (replace(cfg, ppo_time_budget_s=0.0), replace(cfg, ppo_checkpoint="/없는/파일.pt")):
        r = plan_in_boxes({"P002": 1, "P003": 1}, SCENE, PRODUCTS, BOXES, c)
        assert r.success and r.method != "ppo"
        assert any("기존 알고리즘으로 계획" in w for w in r.warnings)
        assert not plan_in_boxes({"P002": 1}, SCENE, PRODUCTS, BOXES, replace(c, ppo_fallback=False)).success


def test_item_that_fits_nowhere_ends_quickly(cfg):
    t = time.monotonic()
    many = [obj(f"C-{i}", "P002", 500 + 20 * i, -100) for i in range(5)]
    plan_in_boxes({"P002": 5}, many, PRODUCTS, BOXES, cfg)
    assert time.monotonic() - t < cfg.ppo_time_budget_s + 20
