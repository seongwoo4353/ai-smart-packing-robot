"""perception_adapter.py 시험: SceneObject(가짜 객체) → ItemSpec."""
import math
from types import SimpleNamespace as NS

import pytest

from packing_looping.hw.config import load_config
from packing_looping.hw.perception_adapter import (PerceptionConfig, PerceptionError, items_from_scene,
                                              resolve_kind, scene_object_to_item)


def quat_z(deg):
    """Z 축으로 deg 돌린 쿼터니언 (x, y, z, w)."""
    half = math.radians(deg) / 2
    return NS(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))


def quat_x(deg):
    half = math.radians(deg) / 2
    return NS(x=math.sin(half), y=0.0, z=0.0, w=math.cos(half))


def scene_object(product_id='OREO_original', class_name='', x=0.65, y=-0.10, z=0.0595, quat=None,
                 dims=(0.0, 0.0, 0.0), confidence=0.9, frame='shelf', instance_id='inst_1'):
    return NS(instance_id=instance_id, perception_result_id='PR-1', product_id=product_id,
              class_name=class_name, confidence=confidence, frame_id=frame,
              pose=NS(position=NS(x=x, y=y, z=z), orientation=quat or quat_z(0.0)),
              dimensions_m=NS(x=dims[0], y=dims[1], z=dims[2]))


@pytest.fixture(scope='module')
def cfg():
    return load_config()


@pytest.fixture(scope='module')
def pcfg(cfg):
    return PerceptionConfig.from_config(cfg)


def test_resolve_kind_db_id_alias_and_class_name(pcfg):
    assert resolve_kind('OREO_original', '', pcfg) == ('oreo', 'OREO_original')
    assert resolve_kind('pepero_box', '', pcfg) == ('pepero', 'pepero_almond')          # 옛 ID
    assert resolve_kind('', 'peppero_almond', pcfg) == ('pepero', 'pepero_almond')      # YOLO 클래스
    assert resolve_kind('unknown', 'mychew_grape', pcfg) == ('mychew', 'jelly_red')
    with pytest.raises(PerceptionError) as e:
        resolve_kind('cola', 'cola', pcfg)
    assert e.value.code == 'UNKNOWN_PRODUCT'


def test_position_mm_size_from_config_and_grip_force(pcfg):
    item, warnings = scene_object_to_item(scene_object(), '', pcfg)
    assert item.name == 'inst_1' and item.kind == 'oreo' and item.product_id == 'OREO_original'
    assert item.center_mm == pytest.approx((650.0, -100.0))
    raw = load_config()['items']['oreo']
    assert item.size_mm == tuple(float(v) for v in raw['size_mm'])
    assert item.yaw_deg == pytest.approx(0.0)
    assert item.grip_force_n == raw['grip_force_n']
    assert warnings == []            # 중심 Z 59.5 = 작업면 34.5 + 50/2


def test_yaw_folds_to_parallel_range(pcfg):
    item, _ = scene_object_to_item(scene_object(quat=quat_z(30.0)), '', pcfg)
    assert item.yaw_deg == pytest.approx(30.0)
    item, _ = scene_object_to_item(scene_object(quat=quat_z(170.0)), '', pcfg)
    assert item.yaw_deg == pytest.approx(-10.0)      # 180° 돌려도 같은 상자


def test_measured_dims_and_object_lying_on_side(pcfg):
    # 로컬 y(짧은 변)가 위를 봄 → 높이 = 짧은 변 0.085, 바닥 = 긴 변 0.16 × 높이 0.02 (빼빼로 세움)
    item, _ = scene_object_to_item(
        scene_object(product_id='pepero_almond', quat=quat_x(90.0), dims=(0.16, 0.085, 0.02),
                     z=0.077), '', pcfg)
    assert item.size_mm == pytest.approx((160.0, 20.0, 85.0))
    assert item.yaw_deg == pytest.approx(0.0)


def test_rejects_tilted_low_confidence_and_bad_frame(pcfg):
    with pytest.raises(PerceptionError) as e:
        scene_object_to_item(scene_object(quat=quat_x(30.0)), '', pcfg)
    assert e.value.code == 'BAD_POSE'
    with pytest.raises(PerceptionError) as e:
        scene_object_to_item(scene_object(confidence=0.2), '', pcfg)
    assert e.value.code == 'LOW_CONFIDENCE'
    with pytest.raises(PerceptionError) as e:
        scene_object_to_item(scene_object(frame='camera_color_optical_frame'), '', pcfg)
    assert e.value.code == 'BAD_FRAME'


def test_header_frame_used_when_object_frame_empty(pcfg):
    with pytest.raises(PerceptionError):
        scene_object_to_item(scene_object(frame=''), 'camera_link', pcfg)
    item, _ = scene_object_to_item(scene_object(frame=''), 'shelf', pcfg)
    assert item.kind == 'oreo'


def test_center_z_warning_only(pcfg):
    _, warnings = scene_object_to_item(scene_object(z=0.20), '', pcfg)
    assert len(warnings) == 1 and '중심 Z' in warnings[0]


def test_items_from_scene_collects_rejections_and_names(cfg):
    objects = [scene_object(instance_id=''), scene_object(product_id='cola', instance_id='x'),
               scene_object(product_id='jelly_red', instance_id='m1', z=0.0395)]
    scene = items_from_scene(objects, 'shelf', cfg)
    assert [it.name for it in scene.items] == ['object_1', 'm1']
    assert [it.kind for it in scene.items] == ['oreo', 'mychew']
    assert len(scene.rejected) == 1 and 'UNKNOWN_PRODUCT' in scene.rejected[0]
