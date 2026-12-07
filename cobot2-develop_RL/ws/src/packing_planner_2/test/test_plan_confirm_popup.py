"""계획 확인 팝업 (2026-11-28): 3D 적재 미리 보기 · 놓는 방향 · 네 / 아니오."""
import os
from types import SimpleNamespace as NS

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("packing_interfaces.msg")

from packing_planner import plan_confirm_popup as pop  # noqa: E402


def _v3(x, y, z):
    return NS(x=x, y=y, z=z)


def _item(seq, pid, corner, size, tipped=False, tip_axis="", method="", grip=52.0, open_=72.0):
    return NS(sequence=seq, instance_id=f"SIM-{seq}", product_id=pid, placement_min_corner_mm=_v3(*corner),
              placed_size_mm=_v3(*size), place_method=method, tipped=tipped, tip_axis=tip_axis,
              gripper_open_width_mm=open_, gripper_grip_width_mm=grip)


def _plan(items, order_id="T-1", is_replan=False, pack_mode="simple"):
    return NS(order_id=order_id, box_id="B002", box_inner_mm=_v3(260, 170, 150),
              box_pose=NS(position=_v3(0.41, 0.15, 0.036)), items=items, space_utilization=0.33,
              warnings=["경고 1"], is_replan=is_replan, pack_mode=pack_mode)


# ------------------------------------------------------------------ 놓는 방향 (가로 · 세로 · 세움)
@pytest.mark.parametrize("size,tipped,tip,method,want", [
    ((222, 52, 52), False, "", "", "눕힘 · 가로"),             # 긴 변이 상자 x 방향
    ((52, 222, 52), False, "", "", "눕힘 · 세로"),             # 긴 변이 상자 y 방향
    ((164, 25, 88), True, "width", "", "세움 (짧은 변↑) · 가로"),
    ((12, 126, 31), True, "length", "", "세움 (긴 변↑) · 세로"),
    ((202, 235, 58), False, "", "push_down", "눕힘 · 세로 (밀어 눕힘)"),
])
def test_orientation_text(size, tipped, tip, method, want):
    assert pop.orientation_text(size, tipped, tip, method) == want
    assert pop.orientation_text(_v3(*size), tipped, tip, method) == want      # 메시지 Vector3 도 됨


def test_plan_summary_has_orientation_and_order():
    msg = _plan([_item(1, "P001", (0, 10, 0), (164, 25, 88), tipped=True, tip_axis="width", grip=25, open_=45),
                 _item(2, "P002", (0, 45, 0), (222, 52, 52))])
    s = pop.plan_summary(msg)
    assert s["box_id"] == "B002" and s["inner"] == (260, 170, 150)
    assert [i["seq"] for i in s["items"]] == [1, 2] and [i["name"] for i in s["items"]] == ["빼빼로", "오레오"]
    assert s["items"][0]["orient"].startswith("세움") and s["items"][1]["orient"] == "눕힘 · 가로"
    assert s["items"][0]["corner"] == (0, 10, 0) and s["items"][0]["size"] == (164, 25, 88)
    assert (s["items"][0]["grip"], s["items"][0]["open"]) == (25, 45)


def test_should_ask_only_first_plan():
    asked = set()
    one = [_item(1, "P001", (0, 0, 0), (164, 88, 25))]
    assert pop.should_ask(_plan(one), asked)
    asked.add("T-1")
    assert not pop.should_ask(_plan(one), asked)                               # 같은 주문은 한 번만
    assert not pop.should_ask(_plan(one, "T-2", is_replan=True), asked)         # 재계획은 묻지 않음
    assert not pop.should_ask(_plan([], "T-3"), asked)                          # 물건 없음
    assert not pop.should_ask(_plan(one, "T-4", pack_mode="box_transfer"), asked)


def test_cuboid_faces():
    f = pop._cuboid_faces(0, 0, 0, 10, 20, 30)
    assert len(f) == 6 and all(len(q) == 4 for q in f)
    zs = sorted({p[2] for q in f for p in q})
    assert zs == [0, 30]


@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="화면(DISPLAY) 없음")
def test_popup_window_draws_3d_and_answers(monkeypatch):
    """실제 Tk 창을 띄워 3D 그림 · 표 · 네 버튼이 동작하는지 (계획 노드 대신 가짜 answer)."""
    import tkinter as tk
    monkeypatch.setattr(pop, "YES_WAIT_S", 9)
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip("Tk 창을 열 수 없음")
    root.withdraw()
    answers = []
    node = NS(answer=lambda oid, yes: answers.append((oid, yes)) or "확인")
    s = pop.plan_summary(_plan([_item(1, "P001", (0, 10, 0), (164, 25, 88), tipped=True, tip_axis="width"),
                                _item(2, "P002", (0, 45, 0), (222, 52, 52))]))
    pop._show(root, node, s)
    win = root.winfo_children()[0]
    root.update()
    widgets = [w.winfo_class() for w in win.winfo_children()]
    assert "Canvas" in widgets                                                  # matplotlib 3D (FigureCanvasTkAgg)
    assert "Treeview" in widgets
    yes = next(w for w in win.winfo_children() if w.winfo_class() == "Frame").winfo_children()[0]
    assert yes.cget("state") == "disabled"                                      # 상자 안내가 끝날 때까지 [네] 를 막음
    yes.invoke()
    assert answers == []
    root.destroy()
    monkeypatch.setattr(pop, "YES_WAIT_S", 0)
    root = tk.Tk()
    root.withdraw()
    pop._show(root, node, s)
    win = root.winfo_children()[0]
    root.update()
    yes = next(w for w in win.winfo_children() if w.winfo_class() == "Frame").winfo_children()[0]
    assert yes.cget("text") == "네"
    yes.invoke()
    assert answers == [("T-1", True)]
    root.destroy()
