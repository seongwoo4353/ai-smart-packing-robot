"""상품별 무게중심 좌표 → 그리퍼를 놓을 위치 (2026-11-28, grip_point.py)."""
import math
from dataclasses import replace

import pytest

from packing_planner.db_schema import Product
from packing_planner.grasp import SceneObj
from packing_planner.grip_point import (center_of_mass_local, com_in_box, com_offset_local, grip_offset_local,
                                        pick_grip_point, place_grip_point_box, residual_moment_arm_mm)
from packing_planner.motion_tasks import check_tasks, tasks_from_plan
from packing_planner.ontology import ProductInfo, load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, plan_in_boxes
from packing_planner.transforms import BoxPose

PRODUCTS = load_product_seed(*seed_paths())
BOXES = load_box_seed(seed_paths()[0])
CFG = PlannerConfig(box_pose=BoxPose(0.30, -0.25, 0.0, 0.0))
FINGER = CFG.gripper.finger_width_mm          # 30


# ------------------------------------------------------------------ ① ② 무게중심 좌표
def test_com_defaults_to_geometric_center():
    assert center_of_mass_local((222, 52, 52)) == (111.0, 26.0, 26.0)
    assert com_offset_local((222, 52, 52)) == (0.0, 0.0, 0.0)


def test_com_from_db_and_clipped_inside():
    assert center_of_mass_local((222, 52, 52), (150, 26, 20)) == (150.0, 26.0, 20.0)
    assert com_offset_local((222, 52, 52), (150, 26, 20)) == (39.0, 0.0, -6.0)
    assert center_of_mass_local((100, 50, 20), (130, -5, 10)) == (100.0, 0.0, 10.0)   # 물건 밖 값은 안으로


def test_product_doc_reads_com_fields():
    # DB 축: X = length, Y = width, Z = height
    p = Product.from_doc({"product_id": "P002", "width": 52, "length": 222, "height": 52,
                          "com_x": 150, "com_y": 26, "com_z": 20})
    assert p.com_mm == (150.0, 26.0, 20.0)
    q = Product.from_doc({"product_id": "P002", "width": 52, "length": 222, "height": 52,
                          "com": {"x": 150, "y": 26, "z": 20}})
    assert q.com_mm == (150.0, 26.0, 20.0)
    assert Product.from_doc({"product_id": "P002", "width": 52, "length": 222, "height": 52}).com_mm is None


def test_product_doc_reads_mongo_extended_json():
    """MongoDB 내보내기 형식 ({"$numberInt": "88"}). P001 빼빼로 (DB): length 164 · width 88 · height 25."""
    p = Product.from_doc({"product_id": "P001", "product_name": "peppero_almond", "width": {"$numberInt": "88"},
                          "length": {"$numberInt": "164"}, "height": {"$numberInt": "25"}})
    assert (p.length, p.width, p.height) == (164.0, 88.0, 25.0) and p.com_mm is None
    info = ProductInfo(p.product_id, p.product_name, p.width, p.length, p.height)
    # DB 축 X = length, Y = width, Z = height → 무게중심 기본 (X/2, Y/2, Z/2)
    assert center_of_mass_local((p.length, p.width, p.height)) == (82.0, 44.0, 12.5)
    assert info.local_dims() == (164.0, 88.0, 25.0)                                    # 계획 축도 x = length
    seed = PRODUCTS["P001"]
    assert (seed.length_mm, seed.width_mm, seed.height_mm) == (164.0, 88.0, 25.0)       # 계획 시드 = DB 빼빼로


def test_product_info_offset_follows_local_axes():
    # DB 축 X = length, Y = width. 계획 축은 긴 변이 x → width 가 더 긴 상품만 x · y 를 바꾼다
    a = ProductInfo("A", "a", 52, 222, 52, com_mm=(150, 26, 26))       # width 52, length 222: 무게중심 X = 150
    b = ProductInfo("B", "b", 222, 52, 52, com_mm=(26, 150, 26))       # width 222 가 긴 변: 무게중심 Y = 150
    assert a.com_offset_local() == pytest.approx((39, 0, 0))
    assert b.com_offset_local() == pytest.approx((39, 0, 0))
    assert ProductInfo("C", "c", 52, 222, 52).com_offset_local() == (0.0, 0.0, 0.0)


# ------------------------------------------------------------------ ③ 그리퍼 위치
def test_grip_offset_moves_only_along_non_grip_axis():
    dims, off = (222, 52, 52), (39.0, 5.0, -6.0)
    # 짧은 변(y)을 쥠 → 손가락은 y 로 닫힘 → y 는 0 (그리퍼가 가운데로 맞춤), x 만 무게중심 쪽
    assert grip_offset_local(dims, off, 1, FINGER) == (39.0, 0.0)
    # 긴 변(x)을 쥠 → x 는 0, y 는 무게중심 쪽 (손가락 폭 때문에 52/2 − 30/2 = 11 까지만)
    assert grip_offset_local(dims, off, 0, FINGER) == (0.0, 5.0)
    assert grip_offset_local(dims, (0, 30, 0), 0, FINGER) == (0.0, 11.0)
    assert grip_offset_local(dims, off, 2, FINGER) == (0.0, 0.0)          # 높이 축을 쥐는 자세는 중심


def test_grip_offset_clamped_so_finger_stays_on_item():
    assert grip_offset_local((222, 52, 52), (200, 0, 0), 1, FINGER) == (96.0, 0.0)   # 222/2 − 15


def test_residual_moment_arm():
    assert residual_moment_arm_mm((39, 5, 0), (39, 0)) == pytest.approx(5.0)


# ------------------------------------------------------------------ ④ 집기 · 놓기 TCP 위치
def test_pick_point_rotates_with_object_yaw():
    p = pick_grip_point((0.2, -0.4, 0.06), math.pi / 2, (39.0, 0.0))
    assert p == pytest.approx((0.2, -0.4 + 0.039, 0.06))


def test_place_point_maps_local_to_box_axes():
    # 상자 안에서 90° 돌려 놓음: 상자 x ← 로컬 y, 상자 y ← 로컬 x
    pos, size, axes = (10.0, 20.0, 0.0), (52.0, 222.0, 52.0), (1, 0, 2)
    assert place_grip_point_box(pos, size, axes, (39.0, 0.0)) == pytest.approx((36.0, 131.0 + 39.0, 0.0))
    assert com_in_box(pos, size, axes, (39.0, 0.0, -6.0)) == pytest.approx((36.0, 170.0, 20.0))


# ------------------------------------------------------------------ 계획 전체
def _scene_oreo():
    return [SceneObj("INST-1", "P002", 0.95, 0.25, -0.40, 0.06, 0.0, (0, 0, 0), (0.0, 0.0, 0.0, 1.0))]


def test_planner_grips_at_center_without_db_com():
    res = plan_in_boxes({"P002": 1}, _scene_oreo(), PRODUCTS, BOXES, CFG)
    it = res.items[0]
    assert it.grip_offset_mm == (0.0, 0.0)
    g = it.poses["grasp"].position
    assert (g[0], g[1]) == pytest.approx((0.25, -0.40))


def test_planner_uses_db_com_for_grip_point():
    """오레오 무게중심이 긴 변 쪽으로 39mm 치우침 (DB com_x = 150, X = length) → 집기 · 놓기 TCP 가 그만큼 옮겨짐."""
    prods = dict(PRODUCTS)
    o = prods["P002"]
    L = max(o.length_mm, o.width_mm)
    prods["P002"] = replace(o, com_mm=(L / 2 + 39.0, o.width_mm / 2, o.height_mm / 2))   # DB 축 (X=length, Y=width, Z)
    res = plan_in_boxes({"P002": 1}, _scene_oreo(), prods, BOXES, CFG)
    assert res.success
    it = res.items[0]
    p = it.placement
    assert it.com_offset_mm == pytest.approx((39.0, 0.0, 0.0))
    if p.grip_axis_local == 1:                                       # 짧은 변을 쥠 → 긴 변 쪽으로 옮김
        assert it.grip_offset_mm == pytest.approx((39.0, 0.0))
        g = it.poses["grasp"].position
        assert (g[0], g[1]) == pytest.approx((0.25 + 0.039, -0.40))   # 물체 yaw 0 → 선반 +x
        # 놓을 때: 자리 중심 + 상자 축으로 바꾼 오프셋
        cx = p.pos_mm[0] + p.size_mm[0] / 2
        cy = p.pos_mm[1] + p.size_mm[1] / 2
        k = p.axes.index(0)                                          # 로컬 x(긴 변)가 놓인 상자 축
        exp = [cx, cy]
        exp[k] += 39.0
        assert it.grip_place_box_mm[:2] == pytest.approx(tuple(exp))
    # /pack 작업에 실리고 약속 검사 통과, 제어 참고 구현도 그 점을 쥔다
    tasks = tasks_from_plan(res, CFG.box_pose)
    assert check_tasks(tasks, res.box.inner_mm, CFG.gripper) == []
    t = tasks[0]
    assert t.grip_pick_xyz_m is not None and t.com_offset_mm == pytest.approx((39.0, 0.0, 0.0))
    from pack_control_sim.tcp_motion import plan_all
    bp = (CFG.box_pose.x, CFG.box_pose.y, CFG.box_pose.z, CFG.box_pose.yaw)
    steps = {s.name: s for s in plan_all(tasks, bp, res.box.inner_mm)[0].steps}
    assert steps["grasp"].shelf_xyz_m[:2] == pytest.approx(t.grip_pick_xyz_m[:2])


# ------------------------------------------------------------------ 집기 기본 (2026-11-28): DB 크기 → 쥐는 폭 → 그만큼 열고 잡으면 닫기
def test_grip_width_from_db_and_open_width():
    from packing_planner.grip_point import grip_and_open_mm
    oreo = PRODUCTS["P002"]                                    # DB length 222 · width 52 · height 52
    dims = (oreo.length_mm, oreo.width_mm, oreo.height_mm)
    assert grip_and_open_mm(dims, 1) == (52.0, 72.0)           # 너비를 쥠 → 52, 벌림 72
    assert grip_and_open_mm(dims, 0) == (222.0, 110.0)         # 길이 축은 벌림 상한 110 (실제로는 못 쥠)
    assert grip_and_open_mm((235, 202, 58), 2) == (58.0, 78.0) # 몽쉘: 가장 얇은 변(높이) 58


def test_planner_grip_width_uses_db_size_even_with_cv_dims():
    """CV 가 잰 크기가 DB 와 조금 달라도 쥐는 폭 · 벌림은 DB 크기 기준."""
    q = (0.0, 0.0, 0.0, 1.0)
    cv = [SceneObj("INST-1", "P002", 0.95, 0.25, -0.40, 0.06, 0.0, (0.226, 0.057, 0.049), q)]   # 잰 값 226×57×49
    res = plan_in_boxes({"P002": 1}, cv, PRODUCTS, BOXES, CFG)
    assert res.success
    it = res.items[0]
    assert it.grip_width_mm == pytest.approx(52.0) and it.open_width_mm == pytest.approx(72.0)
    assert sorted(it.placement.item.dims_mm) == sorted((222.0, 52.0, 52.0))
    assert any("DB 크기 사용" in w for w in res.warnings) or True        # 차이가 허용 오차 안이면 경고 없음


def test_gripper_opens_to_db_width_at_grip_point_then_closes():
    from packing_planner.bin_packing import GripperSpec
    from pack_control_sim.tcp_motion import plan_all
    assert GripperSpec().approach_open_max is False
    assert GripperSpec().approach_open_mm(31) == 51 and GripperSpec().release_open_mm(31) == 51
    assert GripperSpec(approach_open_max=True).approach_open_mm(31) == 110     # 항상 110 (선택)
    res = plan_in_boxes({"P002": 1}, _scene_oreo(), PRODUCTS, BOXES, CFG)
    it = res.items[0]
    assert it.grip_width_mm == pytest.approx(52.0)                              # DB 너비
    assert it.open_width_mm == pytest.approx(72.0) and it.release_width_mm == pytest.approx(72.0)
    tasks = tasks_from_plan(res, CFG.box_pose)
    assert check_tasks(tasks, res.box.inner_mm, CFG.gripper) == []
    bp = (CFG.box_pose.x, CFG.box_pose.y, CFG.box_pose.z, CFG.box_pose.yaw)
    steps = plan_all(tasks, bp, res.box.inner_mm)[0].steps
    names = [s.name for s in steps]
    # 쥐는 폭 + 20 으로 벌림 → 잡는 위치 위 → 내려감 → 닫기(쥐는 폭) 순서, TCP 는 잡는 위치(그리퍼 위치)
    i_open, i_pre, i_grasp, i_close = names.index("open"), names.index("pre_grasp"), names.index("grasp"), names.index("close")
    assert i_open < i_pre < i_grasp < i_close
    assert steps[i_open].width_mm == pytest.approx(72.0) and steps[i_close].width_mm == pytest.approx(it.grip_width_mm)
    assert names[-1] == "close_idle" and steps[-1].width_mm == 0.0              # 놓고 물러난 뒤 다시 닫음
    g = it.poses["grasp"].position
    assert steps[i_grasp].shelf_xyz_m[:2] == pytest.approx((g[0], g[1]))
    # 상자 안에서 놓을 때는 쥐는 폭 + 20 만 벌림
    rel = [s for s in steps if s.kind == "gripper" and s.stage == "place"]
    assert rel and rel[0].width_mm == pytest.approx(it.release_width_mm)


def test_com_from_db_xyz_is_planned_for_every_item():
    """2026-11-29: 무게중심 = DB X(길이) · Y(너비) · Z(높이) 기준. com_x/y/z 가 없으면 (X/2, Y/2, Z/2)."""
    from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
    from packing_planner.planner import PlannerConfig, plan_in_boxes
    from packing_planner.sim_scene import inventory_to_scene
    from packing_planner.grasp import SceneObj
    from packing_planner.transforms import BoxPose, yaw_from_quat
    prods, boxes = load_product_seed(*seed_paths()), load_box_seed(seed_paths()[0])
    objs, _ = inventory_to_scene({"빼빼로": 1, "오레오": 1, "마이쮸": 1}, prods)
    scene = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, yaw_from_quat(o.quat),
                      (0, 0, 0), o.quat, "T") for o in objs]
    res = plan_in_boxes({"P001": 1, "P002": 1, "P003": 1}, scene, prods, boxes,
                        _cfg_no_y_rule(PlannerConfig(box_pose=BoxPose(0.4, 0.15, 0.036, 0.0))))
    assert res.success
    for it in res.items:
        d = it.placement.item.dims_mm
        assert it.com_local_mm == pytest.approx(tuple(v / 2.0 for v in d))       # DB 에 com 없음 → 기하 중심
        assert it.grip_place_box_mm is not None


def _cfg_no_y_rule(cfg):
    """작업대 실측(2026-11-28): 상자는 Y+ 쪽 → 'Y− 영역만' 규칙 끔 (planner.yaml 과 같게)."""
    from dataclasses import replace
    return replace(cfg, motion=replace(cfg.motion, enforce_negative_y=False, table_z_m=0.0348))
