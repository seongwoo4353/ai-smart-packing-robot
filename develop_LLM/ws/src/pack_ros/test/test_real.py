"""world:=real 연결부 (ROS 없이): 상품 · 상자 시드 → 지휘 카탈로그, 주문 JSON → 이름별 수량, 새 영상 없으면 None."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from pack_ros.real import RealObserver, boxes_from_seed, catalog_from_seed, order_names


def prod(pid, name, l, w, h, g=50.0):
    return SimpleNamespace(product_id=pid, product_name=name, length_mm=l, width_mm=w, height_mm=h, weight_g=g,
                           temperature="room", is_valuable=False, fragility=0.3)


PRODUCTS = {"P002": prod("P002", "OREO_original", 222, 52, 52, 110), "P003": prod("P003", "jelly_red", 126, 31, 12)}


def test_catalog_keyed_by_detector_class_name():
    cat = catalog_from_seed(PRODUCTS)
    assert set(cat) == {"OREO_original", "jelly_red"}
    assert cat["OREO_original"].dims == (222.0, 52.0, 52.0) and cat["OREO_original"].weight_g == 110.0


def test_boxes_from_seed_use_length_width_height():
    seed = {"boxes": [{"box_id": "B001", "length": 211, "width": 180, "height": 90}]}
    (b,) = boxes_from_seed(seed)
    assert b.box_id == "B001" and tuple(b.inner_mm) == (211.0, 180.0, 90.0)


def test_order_names_maps_product_id_and_name():
    j = json.dumps({"order_id": "A1", "items": [{"product_id": "P002", "quantity": 2}, "jelly_red"]})
    oid, names = order_names(j, PRODUCTS)
    assert oid == "A1" and names == {"OREO_original": 2, "jelly_red": 1}


def test_order_names_unknown_product_raises():
    with pytest.raises(ValueError):
        order_names(json.dumps({"order_id": "A2", "items": [{"product_id": "P999", "quantity": 1}]}), PRODUCTS)


def test_observer_none_without_new_frame_or_pose():
    poses = SimpleNamespace(at=lambda t: None)
    ob = RealObserver(poses, detect=lambda bgr: [], tcp_to_camera=np.eye(4), vcfg=None, scfg=None)
    assert ob() is None                                   # 영상 없음
    ob.on_frame(1.0, np.zeros((4, 4, 3), np.uint8), np.zeros((4, 4)), ci=SimpleNamespace(fx=1, fy=1, ppx=2, ppy=2))
    assert ob() is None                                   # 영상은 있지만 그 순간 자세가 없음 → 쓰지 않음


def test_observer_uses_each_frame_once():
    poses = SimpleNamespace(at=lambda t: [500.0, 0.0, 400.0, 0.0, 180.0, 0.0])
    ob = RealObserver(poses, detect=lambda bgr: [], tcp_to_camera=np.eye(4), vcfg=None, scfg=None)
    ob.on_frame(1.0, np.zeros((4, 4, 3), np.uint8), np.ones((4, 4)), ci=SimpleNamespace(fx=1, fy=1, ppx=2, ppy=2))
    dets, depth, T = ob()
    assert dets == [] and depth.shape == (4, 4) and T.shape == (4, 4)
    assert ob() is None                                   # 같은 영상을 두 번 쓰지 않음
