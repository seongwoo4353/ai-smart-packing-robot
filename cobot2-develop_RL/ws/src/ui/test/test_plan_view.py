"""화면 계획 미리 보기 계산 (ROS 없이)."""
from types import SimpleNamespace as N

from ui.plan_view import orientation_text, plan_summary, should_ask


def _item(seq, pid, corner, size, tipped=False, method=""):
    return N(sequence=seq, instance_id=f"I{seq}", product_id=pid, placement_min_corner_mm=N(x=corner[0], y=corner[1], z=corner[2]),
             placed_size_mm=N(x=size[0], y=size[1], z=size[2]), tipped=tipped, place_method=method)


def _plan(items, replan=False, order_id="O1", mode="simple"):
    return N(order_id=order_id, box_id="B001", box_inner_mm=N(x=211, y=180, z=90), items=items, space_utilization=0.42,
             is_replan=replan, warnings=[], pack_mode=mode)


def test_summary_orders_items_and_names_box():
    s = plan_summary(_plan([_item(2, "P003", (0, 100, 0), (126, 31, 12)), _item(1, "P001", (0, 0, 0), (164, 88, 25))]))
    assert s["box_label"] == "1호" and [i["seq"] for i in s["items"]] == [1, 2]
    assert [i["name"] for i in s["items"]] == ["빼빼로", "마이쮸"] and s["inner"] == [211, 180, 90]


def test_ask_only_first_plan_once():
    asked = set()
    assert should_ask(_plan([_item(1, "P001", (0, 0, 0), (1, 1, 1))]), asked)
    asked.add("O1")
    assert not should_ask(_plan([_item(1, "P001", (0, 0, 0), (1, 1, 1))]), asked)
    assert not should_ask(_plan([_item(1, "P001", (0, 0, 0), (1, 1, 1))], replan=True, order_id="O2"), set())
    assert not should_ask(_plan([], order_id="O3"), set())


def test_orientation_text():
    assert orientation_text(164, 88, False) == "눕힘 · 가로"
    assert orientation_text(31, 126, True) == "세움 · 세로"
