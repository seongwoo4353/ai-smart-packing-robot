"""motion_tasks: 계획 ↔ 제어 /pack 약속 (작업 목록 · 검사 · 결과) 테스트 (ROS 없이)."""
import math
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from packing_planner.grasp import SceneObj
from packing_planner.motion_tasks import (check_tasks, interpret_result, make_result, tasks_from_msg,
                                          tasks_from_plan)
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, create_plan, plan_in_boxes
from packing_planner.sim_scene import inventory_to_scene
from packing_planner.transforms import quat_from_yaw

PRODUCTS = load_product_seed(*seed_paths())
BOXES = load_box_seed(seed_paths()[0])
CFG = PlannerConfig()


def _plan(inv, order, yaw=0.0):
    objs, _ = inventory_to_scene(inv, PRODUCTS)
    shelf = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, yaw, quat=quat_from_yaw(yaw))
             for o in objs]
    res = plan_in_boxes(order, shelf, PRODUCTS, BOXES, CFG)
    assert res.success, res.message
    return res


def _tool_fields(it):
    tp = it.tool_push
    if tp is None:
        return {}
    r, s_ = tp.release_pos_mm, it.placement.size_mm
    return dict(release_center_mm=NS(x=r[0] + s_[0] / 2, y=r[1] + s_[1] / 2, z=r[2]), push_axis_in_box=tp.axis_name,
                push_dir=tp.sign, push_distance_mm=tp.dist_mm)


def _to_msg(res, box_pose=CFG.box_pose):
    """planner 노드 _to_plan_msg 와 같은 필드를 가진 가짜 메시지 (제어가 받는 모양)."""
    v3 = lambda a: NS(x=a[0], y=a[1], z=a[2])
    q = quat_from_yaw(box_pose.yaw)
    items = []
    for it in res.items:
        p, o = it.placement, it.pick_obj
        oq = o.quat or quat_from_yaw(o.yaw_rad)
        items.append(NS(
            sequence=it.sequence, instance_id=it.instance_id, product_id=it.product_id,
            pick_pose=NS(pose=NS(position=v3((o.x_m, o.y_m, o.z_m)), orientation=NS(x=oq[0], y=oq[1], z=oq[2], w=oq[3]))),
            place_center_mm=v3((p.pos_mm[0] + p.size_mm[0] / 2, p.pos_mm[1] + p.size_mm[1] / 2, p.pos_mm[2])),
            placed_size_mm=v3(p.size_mm),
            grip_axis_on_object="height" if p.item.push_down else ["length", "width", "height"][p.grip_axis_local],
            grip_axis_in_box="xy"[p.grip_axis_box], gripper_open_width_mm=it.open_width_mm,
            gripper_grip_width_mm=it.grip_width_mm, gripper_release_width_mm=it.release_width_mm,
            weight_g=p.item.weight_g, tipped=p.tipped,
            tip_axis=["length", "width", "height"][p.axes[2]] if p.tipped else "",
            place_method="push_down" if p.item.push_down else ("tool_push" if it.tool_push else ""),
            **_tool_fields(it)))
    return NS(items=items, box_pose=NS(position=v3((box_pose.x, box_pose.y, box_pose.z)),
                                       orientation=NS(x=q[0], y=q[1], z=q[2], w=q[3])))


# ------------------------------------------------------------------------------------------- 작업 목록
def test_tasks_from_plan_basic():
    res = _plan({"빼빼로": 2, "마이쮸": 1}, {"P001": 2, "P003": 1})
    tasks = tasks_from_plan(res, CFG.box_pose)
    assert [t.instance_id for t in tasks] == [it.instance_id for it in res.items]
    for t, it in zip(tasks, res.items):
        p = it.placement
        assert t.min_corner_mm == pytest.approx(p.pos_mm)
        assert t.floor_mm == pytest.approx(p.pos_mm[2]) and t.height_mm == pytest.approx(p.size_mm[2])
        # 2026-11-28: 벌림 = DB 크기로 정한 쥐는 폭 + 20 (집으러 갈 때 · 놓을 때 같음)
        assert t.open_width_mm == pytest.approx(min(t.grip_width_mm + 20, 110))
        assert t.release_width_mm == pytest.approx(t.open_width_mm)
        assert -math.pi / 2 - 1e-9 < t.pick_grip_yaw_rad <= math.pi / 2 + 1e-9


def test_grip_yaw_rules():
    """빼빼로는 짧은 변(width)을 쥔다 → 물체 yaw 0 이면 손가락 선 90°, 물체 yaw 30° 면 120° → -60°."""
    t0 = tasks_from_plan(_plan({"빼빼로": 1}, {"P001": 1}), CFG.box_pose)[0]
    assert t0.grip_axis_on_object == "width" and t0.pick_grip_yaw_rad == pytest.approx(math.pi / 2)
    t30 = tasks_from_plan(_plan({"빼빼로": 1}, {"P001": 1}, yaw=math.radians(30)), CFG.box_pose)[0]
    assert math.degrees(t30.pick_grip_yaw_rad) == pytest.approx(-60)
    expect_box = 0.0 if t0.grip_axis_in_box == "x" else 90.0
    assert math.degrees(t0.place_grip_yaw_rad) == pytest.approx(expect_box)


def test_tasks_from_msg_matches_plan():
    """제어가 메시지로 받아 푼 작업 == 계획이 보낸 작업."""
    res = _plan({"빼빼로": 2, "오레오": 1, "마이쮸": 2}, {"P001": 1, "P002": 1, "P003": 2})
    a, b = tasks_from_plan(res, CFG.box_pose), tasks_from_msg(_to_msg(res))
    assert len(a) == len(b)
    for x, y in zip(a, b):
        assert (x.instance_id, x.grip_axis_on_object, x.grip_axis_in_box) == (y.instance_id, y.grip_axis_on_object,
                                                                             y.grip_axis_in_box)
        assert x.place_center_shelf_m == pytest.approx(y.place_center_shelf_m)
        assert x.pick_grip_yaw_rad == pytest.approx(y.pick_grip_yaw_rad)
        assert x.place_grip_yaw_rad == pytest.approx(y.place_grip_yaw_rad)


# ------------------------------------------------------------------------------------------- 검사
def test_check_tasks_ok_for_planner_output():
    res = _plan({"빼빼로": 2, "오레오": 1, "마이쮸": 2}, {"P001": 2, "P002": 1, "P003": 2})
    assert check_tasks(tasks_from_plan(res, CFG.box_pose), res.box.inner_mm, CFG.gripper, fixed=[]) == []


def test_check_tasks_catches_order_and_limits():
    # 바닥을 먼저 채우므로 쌓이려면 바닥에 다 안 들어가는 개수가 필요 (빼빼로 4개 → 1호 바닥에 2개 + 위에 2개)
    res = _plan({"빼빼로": 4}, {"P001": 4})
    tasks = tasks_from_plan(res, CFG.box_pose)
    box = res.box.inner_mm
    stacked = [t for t in tasks if t.floor_mm > 0]
    assert stacked, "빼빼로 2개는 쌓이는 배치여야 이 시험이 의미 있음"
    swapped = [replace(t, sequence=k + 1) for k, t in enumerate(reversed(tasks))]   # 위 물건을 먼저 놓음
    assert any("받치는 물건" in e for e in check_tasks(swapped, box, fixed=[]))
    wide = [replace(tasks[0], open_width_mm=120.0)] + tasks[1:]
    assert any("RG2 최대" in e for e in check_tasks(wide, box, fixed=[]))
    out = [replace(tasks[0], place_center_box_mm=(box[0], 50.0, 0.0))] + tasks[1:]
    assert any("범위 밖" in e for e in check_tasks(out, box, fixed=[]))
    dup = [tasks[0], replace(tasks[1], instance_id=tasks[0].instance_id)]
    assert any("중복" in e for e in check_tasks(dup, box, fixed=[]))
    assert check_tasks(swapped, box, fixed=None) == []          # 재계획 goal 처럼 고정 물건을 모르면 지지 검사 생략


# ------------------------------------------------------------------------------------------- 결과
IDS = ["A", "B", "C"]


def test_make_result_success_and_failure():
    ok = make_result(IDS, IDS)
    assert ok["success"] and ok["completed_count"] == 3 and ok["reason_code"] == ""
    f = make_result(IDS, ["A"], "B", "pre_place", "IK_FAILED", holding_item=True)
    assert not f["success"] and f["completed_instance_ids"] == ["A"] and f["failed_instance_ids"] == ["B"]
    assert f["holding_item"]


@pytest.mark.parametrize("args", [
    (["B"], "C", "grasp", "GRASP_FAILED"),        # 성공 목록이 앞부분이 아님
    (["A"], "C", "grasp", "GRASP_FAILED"),        # 실패 물건이 성공 다음 물건이 아님
    (["A"], "B", "grasp", "DROPPED"),             # 모르는 이유
    (["A"], "B", "place", "PLACE_OFFSET"),        # 틀어졌는데 실제 위치 없음
])
def test_make_result_rejects_broken_reports(args):
    with pytest.raises(ValueError):
        make_result(IDS, *args)


def test_interpret_result_actions():
    assert interpret_result(make_result(IDS, IDS), IDS).action == "DONE"
    g0 = interpret_result(make_result(IDS, [], "A", "grasp", "GRASP_FAILED"), IDS)
    assert g0.action == "REPLAN_FULL" and g0.completed_count == 0          # 상자가 비었으면 처음부터
    ik0 = interpret_result(make_result(IDS, [], "A", "pre_place", "IK_FAILED"), IDS)
    assert ik0.action == "REPLAN" and ik0.reason_code == "IK_FAILED"       # 같은 배치 다시 보내지 않게 자리 막기
    g1 = interpret_result(make_result(IDS, ["A"], "B", "grasp", "GRASP_FAILED"), IDS)
    assert g1.action == "REPLAN" and g1.completed_count == 1
    po = interpret_result(make_result(IDS, ["A"], "B", "place", "PLACE_OFFSET", placed_actual={"B": (1, 2, 0)}), IDS)
    assert po.action == "REPLAN" and po.placed_actual == {"B": (1, 2, 0)}
    assert interpret_result(make_result(IDS, [], "A", "grasp", "GRASP_FAILED"), IDS, already_in_box=2).action == "REPLAN"


def test_interpret_result_tolerates_bad_control_reports():
    bad = {"success": False, "completed_count": 1, "completed_instance_ids": ["B"], "failed_item_id": "X",
           "reason_code": "DROPPED", "placed_actual_ids": [], "placed_actual_min_corner_mm": []}
    out = interpret_result(bad, IDS)
    assert out.action == "REPLAN" and out.completed_count == 1 and out.failed_item_id == "B"
    assert out.reason_code == "GRASP_FAILED" and len(out.warnings) == 3
    no_pose = {"success": False, "completed_count": 1, "failed_item_id": "B", "reason_code": "PLACE_OFFSET"}
    assert interpret_result(no_pose, IDS).action == "STOP"
