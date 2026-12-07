"""RosBus(ROS 없이) · 상품/상자 시드 · 노드(world:=sim, rclpy 있으면) 시험."""
import json
import threading
import time

import pytest

from packing_looping.adapters import assemble
from packing_looping.contracts import MODE_TOPIC, Ev, Mode, ModeCmd, Stage
from packing_looping.fakes import KinSim
from packing_looping.ros.bus import RosBus, to_json
from packing_looping.ros.real import boxes_from_seed, catalog_from_seed, order_names
from packing_looping.seed.ontology import load_product_seed, seed_paths


# ------------------------------------------------------------------ RosBus
def test_rosbus_post_is_deferred_until_pump_and_exports_json():
    bus, got, out = RosBus(lambda: 1.5), [], []
    bus.subscribe(Ev.ORDER, got.append)
    bus.export(MODE_TOPIC, out.append)
    t = threading.Thread(target=lambda: bus.post(Ev.ORDER, {"items": {"A": 1}}, "o9"))
    t.start()
    t.join()
    assert got == []                                   # 다른 스레드에서 넣어도 바로 처리하지 않음
    assert bus.pump() == 1
    assert got[0].order_id == "o9" and got[0].t == 1.5 and got[0].seq == 1
    bus.publish(MODE_TOPIC, ModeCmd(Mode.SLOW, 0.3, "o9", 1, 1.0, 0.3))
    d = json.loads(out[0])
    assert d["mode"] == "SLOW" and d["kind"] == MODE_TOPIC


def test_to_json_handles_numpy_and_nested_dataclasses():
    import numpy as np
    s = to_json("x", {"a": np.array([1.0, 2.0]), "m": Mode.PAUSE_AND_OBSERVE, "t": (1, 2)})
    assert json.loads(s) == {"a": [1.0, 2.0], "m": "PAUSE_AND_OBSERVE", "t": [1, 2], "kind": "x"}


# ------------------------------------------------------------------ 시드
def seed():
    products = load_product_seed(*seed_paths())
    with open(seed_paths()[0], encoding="utf-8") as f:
        boxes = boxes_from_seed(json.load(f))
    return products, catalog_from_seed(products), boxes


def test_seed_loads_products_boxes_and_orders():
    products, catalog, boxes = seed()
    assert len(catalog) >= 2 and len(boxes) >= 1
    name = next(iter(catalog))
    pid = next(k for k, p in products.items() if p.product_name == name)
    oid, names = order_names(json.dumps({"order_id": "o1", "order_status": "ok",
                                         "items": [{"product_id": pid, "quantity": 2}]}), products)
    assert oid == "o1" and names == {name: 2}


def test_sim_order_with_seed_catalog():
    _, catalog, boxes = seed()
    names = list(catalog)[:2]
    sim = KinSim({f"o{i}": (n, catalog[n].dims, xy) for i, (n, xy) in enumerate(zip(names, [(-50.0, 0.0), (150.0, 0.0)]))})
    s, perc, *_ = assemble(sim, catalog, boxes, (450.0, -100.0, 0.0), (-150.0, 250.0, -150.0, 300.0))
    sim.perception = perc
    s.hooks.append(sim.tick)
    s.run(lambda x: x.clock.t >= 0.5)
    s.order({n: 1 for n in names})
    s.run(lambda x: x.conductor.stage not in (Stage.PERCEIVE, Stage.PLAN), 5)   # 새 관측 기다림 (settle)
    assert s.conductor.stage == Stage.WAIT_CONFIRM, s.stages()
    s.send(Ev.CONFIRM)
    assert s.run(t_max=120) == Stage.DONE, s.stages()


# ------------------------------------------------------------------ 노드 (world:=sim)
def test_node_sim_order_confirm_cancel():
    rclpy = pytest.importorskip("rclpy")
    from std_msgs.msg import String

    from packing_looping.ros.node import LoopingNode
    rclpy.init()
    try:
        node = LoopingNode()
        products, catalog, _ = seed()
        names = list(catalog)[:2]
        pids = [next(k for k, p in products.items() if p.product_name == n) for n in names]
        alerts = []
        node.alert_pub.publish = lambda m: alerts.append(json.loads(m.data))
        ex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(node)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:                  # 수령 촬영 (트랙 확정)
            ex.spin_once(timeout_sec=0.02)
        node.on_order(String(data=json.dumps({"order_id": "n1", "order_status": "ok",
                                              "items": [{"product_id": p, "quantity": 1} for p in pids]})))
        spin = lambda sec: [ex.spin_once(timeout_sec=0.02) for _ in range(int(sec / 0.02))]  # noqa: E731
        end = time.monotonic() + 5.0                   # 새 관측(settle) · 계획 스레드 기다림
        while node.sys.conductor.stage != Stage.WAIT_CONFIRM and time.monotonic() < end:
            ex.spin_once(timeout_sec=0.02)
        assert node.sys.conductor.stage == Stage.WAIT_CONFIRM, node.sys.stages()
        node.on_confirm(String(data="yes"))
        spin(1.0)
        assert node.sys.conductor.stage == Stage.EXECUTE
        assert node.sys.motion.port.ex.busy                    # 가상 로봇이 실제로 움직이는 중
        node.on_command(String(data="cancel"))
        spin(0.1)
        assert node.sys.conductor.stage == Stage.CANCELLED
        assert [a["code"] for a in alerts] == ["BOX_SELECTED", "ORDER_CANCELLED"]
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
