"""주문 → 강화학습 계획 → /pack (가짜 제어) → CV 확인(가짜 인지) → 안 담기면 강화학습부터 다시 (2026-11-30). 로봇 없음.

ROS · packing_interfaces · torch · shapely 가 있을 때만 (planner 파이썬 .phase2-venv 로 돌린다).
"""
import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("shapely")
pytest.importorskip("rclpy")
pytest.importorskip("packing_interfaces.action")

from packing_planner.phase2_ppo import TwoPolicy                                   # noqa: E402
from test_ros_flow import KO, Harness, after_each_pack, codes, ros_context  # noqa: E402,F401


@pytest.fixture
def flow(request, tmp_path):
    torch.manual_seed(3)
    path = tmp_path / "ppo_5mm.pt"
    torch.save({"model": TwoPolicy().state_dict(), "grid_mm": 5}, path)
    extra = getattr(request, "param", {})
    h = Harness(auto_select=True, inventory={"빼빼로": 1, "마이쮸": 1},
                planner_params={"pack.per_item": True, "pack.verify": "on", "phase": 2, "planner.mode": "ppo",
                                "planner.ppo_checkpoint": str(path), "planner.ppo_execute": True, "confirm.min_wait_s": 0.0, **extra})
    yield h
    h.close()


BOTH = {"빼빼로": 1, "마이쮸": 1}


def left(p):
    return {n: 1 for q, n in KO.items() if q != p}


def run(flow, views, end="ORDER_DONE"):
    after_each_pack(flow, views)
    flow.order(BOTH, box=None)
    flow._wait(lambda: flow.previews, 60, "강화학습 계획")
    answer_yes(flow)
    flow._wait(lambda: any(a["code"] == end for a in flow.alerts), 120, end)


def answer_yes(flow):
    import time
    from packing_interfaces.srv import PlanConfirm
    cli = flow.client.create_client(PlanConfirm, "/plan/confirm")
    assert cli.wait_for_service(timeout_sec=5)
    for _ in range(40):                       # 계획 노드가 확인을 기다릴 때까지
        fut = cli.call_async(PlanConfirm.Request(order_id="T-1", confirm=True))
        end = time.monotonic() + 3
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        if fut.done() and fut.result().accepted:
            return
        time.sleep(0.25)
    raise AssertionError("확인이 받아들여지지 않음")


def test_ppo_loads_one_by_one_with_cv_check(flow):
    run(flow, [left, lambda p: {}])
    assert [len(p.items) for p, _ in flow.pack.history] == [1, 1]
    assert codes(flow, "ITEM_LOADED", "ITEM_RELOAD") == ["ITEM_LOADED", "ITEM_LOADED"]


def test_ppo_first_not_loaded_starts_over(flow):
    run(flow, [lambda p: BOTH, left, lambda p: {}])
    assert len(flow.pack.history) == 3
    assert codes(flow, "ITEM_LOADED", "ITEM_RELOAD") == ["ITEM_RELOAD", "ITEM_LOADED", "ITEM_LOADED"]


def test_ppo_second_not_loaded_keeps_first(flow):
    run(flow, [left, lambda p: {KO[p]: 1}, lambda p: {}])
    goals = [p for p, _ in flow.pack.history]
    assert list(goals[2].fixed_instance_ids) == [goals[0].items[0].instance_id]
    assert codes(flow, "ITEM_LOADED", "ITEM_RELOAD") == ["ITEM_LOADED", "ITEM_RELOAD", "ITEM_LOADED"]


@pytest.mark.parametrize("flow", [{"planner.ppo_execute": False}], indirect=True)
def test_preview_never_sends_pack(flow):
    flow.order(BOTH, box=None)
    flow._wait(lambda: codes(flow, "PPO_PREVIEW"), 60, "PPO_PREVIEW")
    assert not flow.pack.history


@pytest.mark.parametrize("flow", [{"planner.ppo_execute": False, "planner.ppo_time_budget_s": 0.0}], indirect=True)
def test_preview_never_sends_pack_even_with_fallback(flow):
    flow.order(BOTH, box=None)
    flow._wait(lambda: codes(flow, "PPO_PREVIEW"), 60, "PPO_PREVIEW")
    assert not flow.pack.history and "기존 알고리즘" in flow.alerts[-1]["text"]
