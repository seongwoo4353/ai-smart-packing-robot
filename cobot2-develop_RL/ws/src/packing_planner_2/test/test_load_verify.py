"""물건마다 CV 로 담겼는지 판단 (load_verify.py, 2026-11-30). ROS 없이."""
import math
from dataclasses import dataclass, replace

import pytest

from packing_planner import load_verify as lv
from packing_planner.box_frame import box_poses_from_specs
from packing_planner.grasp import SceneObj
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, plan_in_boxes, replan_remaining
from packing_planner.transforms import BoxPose


@dataclass(frozen=True)
class O:
    instance_id: str
    product_id: str
    confidence: float = 0.9


def view(*pids, inside=(), rejected=0):
    return lv.View([O(f"c{i}", p) for i, p in enumerate(pids)], [O(f"b{i}", p) for i, p in enumerate(inside)], rejected)


@pytest.mark.parametrize("before, after, want", [
    (view("P002", "P003"), view("P003"), lv.LOADED),                          # 작업대에서 없어짐
    (view("P002", "P003"), view("P002", "P003"), lv.NOT_LOADED),              # 그대로 (옮겨져 있어도 개수는 같음)
    (view("P002"), view(), lv.LOADED),                                        # 작업대가 빔
    (view("P002", "P002"), view("P002"), lv.LOADED),                          # 같은 상품 2개 중 1개
    (view("P002", "P002"), view("P002", "P002"), lv.NOT_LOADED),
    (view("P002"), view(rejected=1), lv.UNKNOWN),                             # 넘어져 크기가 안 맞는 물건
    (view("P002"), view(inside=["P002"]), lv.LOADED),                         # 상자 안에 보임
])
def test_judge(before, after, want):
    assert lv.judge(before, after, "P002", 0.6)[0] == want


def test_low_confidence_not_counted():
    b = lv.View([O("a", "P002", 0.9)], [])
    assert lv.judge(b, lv.View([O("a", "P002", 0.3)], []), "P002", 0.6)[0] == lv.LOADED


@pytest.mark.parametrize("table, box, want", [
    (lv.LOADED, True, lv.LOADED), (lv.LOADED, False, lv.CONFLICT), (lv.LOADED, None, lv.LOADED),
    (lv.NOT_LOADED, False, lv.NOT_LOADED), (lv.NOT_LOADED, True, lv.CONFLICT), (lv.UNKNOWN, True, lv.UNKNOWN)])
def test_combine_with_box_view(table, box, want):
    assert lv.combine((table, "t"), box, "b")[0] == want


def test_empty_table_only_when_nothing_seen():
    head = "PerceptionError: 40장 안에 '모든 물건이 화면 안 · 5장 연속 같음' 장면 없음 | 마지막 장면: "
    assert lv.empty_table(head + "인식 0개 | 다 보인 장면 0/40장, 최장 연속 0장")
    assert not lv.empty_table(head + "인식 0개 | 다 보인 장면 3/40장, 최장 연속 2장")       # 깜빡임
    assert not lv.empty_table(head + "OREO_original 0.94(가장자리: 아래) | 다 보인 장면 0/40장, 최장 연속 0장")
    assert not lv.empty_table("PerceptionError: 카메라 영상 없음 (5.0초)")
    assert lv.empty_table("선반 위 물건 없음 (시험용)")
    assert not lv.empty_table("0개 인식, 제외 1개 (작업대에 물건이 없거나 모두 제외됨)")
    assert lv.rejected_count("2개 인식, 제외 1개") == 1 and lv.rejected_count("2개 인식") == 0


def test_speech():
    assert lv.loaded_speech("OREO_original") == "오레오가 잘 적재 되었습니다."
    assert lv.loaded_speech("pepero_almond") == "빼빼로가 잘 적재 되었습니다."
    assert lv.loaded_speech("jelly_red") == "마이쮸가 잘 적재 되었습니다."
    assert lv.loaded_speech("pie") == "몽쉘이 잘 적재 되었습니다."
    assert lv.RELOAD_SPEECH == "적재를 다시 진행합니다."


def _obj(iid, pid, x, y, deg):
    a = math.radians(deg)
    return SceneObj(iid, pid, 0.9, x / 1000, y / 1000, 0.05, a, (0.0, 0.0, 0.0), (0.0, 0.0, math.sin(a / 2), math.cos(a / 2)), "PR")


def test_reload_after_demo_1130_is_planned():
    """11-30 12:45 시연 좌표: 마이쮸가 담긴 뒤 오레오(같은 번호 CAM-001)를 다시 적재 → 이전에는 '인식 0개' 로 실패."""
    products, boxes = load_product_seed(*seed_paths()), load_box_seed(seed_paths()[0])
    cfg = PlannerConfig(box_poses=box_poses_from_specs(boxes), box_pose=BoxPose(0.28, 0.06, 0.0348, 0.0))
    cfg = replace(cfg, motion=replace(cfg.motion, table_z_m=0.0348, enforce_negative_y=False),
                  gripper=replace(cfg.gripper, finger_clearance_mm=15.0, open_margin_mm=15.0))
    s = [_obj("CAM-001", "P003", 592, -278, 2), _obj("CAM-002", "P002", 601, -212, 6)]
    first = plan_in_boxes({"P002": 1, "P003": 1}, s, products, boxes, cfg)
    assert first.success
    k = 1                                                   # 첫 물건은 담겼고 두 번째가 안 담김
    placed, failed = first.items[0], first.items[1]
    again = _obj(placed.instance_id, failed.product_id, 589, -121, 0)      # 다시 본 장면: 번호가 겹침
    assert replan_remaining(first, k, "", "", [again], products, cfg).error_code == "ORDER_MISMATCH"
    fixed = lv.unique_ids([again], {placed.instance_id}, 3)
    res = replan_remaining(first, k, "", "", fixed, products, cfg)
    assert res.success and [i.product_id for i in res.items] == [failed.product_id]
    assert [i.instance_id for i in res.fixed_items] == [placed.instance_id]


def test_depth_clear_message():
    from packing_planner.load_verify import depth_clear, empty_table
    m = "PerceptionError: 40장 안에 … | 마지막 장면: 인식 0개 | 다 보인 장면 0/40장, 최장 연속 0장"
    assert empty_table(m) and depth_clear(m) is None
    assert depth_clear(m + " | 깊이: 작업대 비어 있음 (물체 점 3개)") is True
    assert depth_clear(m + " | 깊이: 물체 있음 (점 900개)") is False
    assert depth_clear(m + " | 깊이: 작업면이 안 보임 (점 10개)") is None


def test_lying_products_and_resolve():
    """2026-12-03: 인지가 '누움' 으로 제외한 물건으로 애매한 확인을 판단."""
    from packing_planner.load_verify import LOADED, NOT_LOADED, UNKNOWN, lying_products, resolve_lying
    m = "0개 인식, 제외 1개 (누움: P004) (작업대에 물건이 없거나 모두 제외됨)"
    assert lying_products(m) == ["P004"]
    assert lying_products("1개 인식, 제외 1개") == []
    assert resolve_lying(UNKNOWN, "", "P004", m)[0] == NOT_LOADED
    assert resolve_lying(UNKNOWN, "", "P003", m)[0] == LOADED
    assert resolve_lying(UNKNOWN, "", "P003", "0개 인식, 제외 2개 (누움: P004)")[0] == UNKNOWN
    assert resolve_lying(LOADED, "", "P004", m)[0] == LOADED
