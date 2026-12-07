"""물건 하나를 넣을 때마다 작업대 다시 확인 (recheck.py, 2026-11-29). ROS 없이."""
from types import SimpleNamespace as N

from packing_planner.recheck import MISSING, MOVED, check_remaining, drop_picked, hidden_extra, outside_box
from packing_planner.transforms import BoxPose


def obj(pid, x_mm, y_mm, iid="o"):
    return N(instance_id=iid, product_id=pid, x_m=x_mm / 1000.0, y_m=y_mm / 1000.0)


def item(iid, pid, x_mm, y_mm):
    return N(instance_id=iid, product_id=pid, pick_obj=obj(pid, x_mm, y_mm))


def test_same_scene_is_ok_and_extra_unordered_ignored():
    remaining = [item("P001_1", "P001", 300, -200), item("P003_1", "P003", 450, -200)]
    seen = [obj("P003", 452, -198), obj("P001", 301, -201), obj("P002", 100, -100)]   # 오레오: 주문에 없음
    assert check_remaining(remaining, seen, 30.0) == []


def test_moved_and_missing():
    remaining = [item("P001_1", "P001", 300, -200), item("P003_1", "P003", 450, -200)]
    got = check_remaining(remaining, [obj("P001", 350, -200)], 30.0)
    assert [(i, k) for i, k, _ in got] == [("P001_1", MOVED), ("P003_1", MISSING)]
    assert "50 mm" in got[0][2]


def test_same_product_matched_one_to_one():
    remaining = [item("a", "P001", 300, -200), item("b", "P001", 300, -300)]
    assert check_remaining(remaining, [obj("P001", 300, -200)], 30.0)[0][:2] == ("b", MISSING)   # 하나만 보임
    assert check_remaining(remaining, [obj("P001", 300, -300), obj("P001", 300, -200)], 30.0) == []


def test_items_without_pick_obj_are_skipped():
    assert check_remaining([N(instance_id="x", product_id="P001", pick_obj=None)], [], 30.0) == []


def test_objects_inside_box_are_dropped():
    pose = BoxPose(0.28, 0.06, 0.0, 0.0)                       # 상자 안쪽 모서리 (280, 60) mm
    inside, near, table = obj("P001", 380, 150), obj("P001", 285, 55), obj("P001", 300, -200)
    kept = outside_box([inside, near, table], pose, (211.0, 180.0, 90.0))
    assert kept == [table]                                     # 상자 안 · 여유(10 mm) 안은 뺌


def test_hidden_extra_take_all_and_named_order():
    seen = [obj("P003", 470, -180), obj("P002", 100, -100)]
    assert hidden_extra({"P002": 1}, True, ["P002"], seen) == {"P003": 1, "P002": 1}    # 적재 진행: 보이는 것 전부
    assert hidden_extra({"P002": 1, "P003": 2}, False, ["P002", "P003"], seen) == {"P003": 1}   # 주문 2개 중 1개 넣음
    assert hidden_extra({"P002": 1}, False, ["P002"], seen) == {}                       # 주문 다 넣음 → 더 안 넣음
    assert hidden_extra({"P002": 1}, True, ["P002"], []) == {}


def test_drop_picked_removes_items_seen_at_their_pick_spot():
    placed = [item("P002_1", "P002", 469, -184)]
    seen = [obj("P002", 470, -185), obj("P003", 470, -185), obj("P002", 300, -100)]
    assert [(o.product_id, o.x_m) for o in drop_picked(seen, placed, 30.0)] == [("P003", 0.47), ("P002", 0.3)]
