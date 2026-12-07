from copy import deepcopy

import pytest

from packing_planner.ontology import ProductInfo
from phase2_robot_test import build_order


def sample():
    order = {"order_id": "TEST-1", "items": [{"product_id": "P001", "quantity": 1}]}
    scene = {"success": True, "message": "", "header": {"frame_id": "shelf"}, "objects": [{
        "instance_id": "obj-1", "product_id": "", "class_name": "sample_box", "confidence": .99,
        "frame_id": "shelf", "pose": {"position": {"x": .4, "y": -.35, "z": .05},
        "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.}},
        "dimensions_m": {"x": .05, "y": .04, "z": .03},
    }]}
    products = {"P001": ProductInfo("P001", "sample_box", 40, 50, 30, weight_g=120)}
    return order, scene, products


def test_camera_and_order_are_joined_to_catalogue():
    entry, _ = build_order(*sample())
    assert entry["order_id"] == "TEST-1"
    assert entry["items"] == [{"instance_id": "obj-1", "product_id": "P001",
                               "dims_mm": (50., 40., 30.), "shape": "box", "weight_g": 120}]


def test_capture_requires_shelf_frame_and_unique_instance_ids():
    order, scene, products = sample()
    scene["objects"][0]["frame_id"] = "camera_link"
    with pytest.raises(ValueError, match="shelf frame"):
        build_order(order, scene, products)
    order, scene, products = sample()
    scene["objects"].append(deepcopy(scene["objects"][0]))
    with pytest.raises(ValueError, match="duplicate"):
        build_order(order, scene, products)
