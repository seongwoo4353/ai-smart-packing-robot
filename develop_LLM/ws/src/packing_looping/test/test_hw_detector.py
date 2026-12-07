"""detector.py 시험: RF-DETR(supervision) 결과 → Detection, 모델 파일 고르기. rfdetr · ultralytics 없이."""
import types

import numpy as np
import pytest

from packing_looping.hw.detector import detect, detections_from_supervision, load_model
from packing_looping.hw.vision_refine import VisionError

NAMES = ['Diget', 'OREO_original', 'chocob', 'chocopick', 'chocoss', 'jelly_red', 'peppero_almond', 'pie']


def sv_result(masks, conf=(0.9,), cid=(1,)):
    return types.SimpleNamespace(xyxy=np.array([[10, 20, 50, 60]] * len(masks), float),
                                 confidence=np.array(conf), class_id=np.array(cid), mask=np.array(masks))


def test_supervision_to_detection_keeps_full_size_mask():
    m = np.zeros((120, 160), bool)
    m[20:60, 10:50] = True
    dets = detections_from_supervision(sv_result([m]), (120, 160, 3), 0.6, lambda i: NAMES[i])
    assert len(dets) == 1 and dets[0].class_name == 'OREO_original' and dets[0].mask.sum() == 40 * 40
    assert dets[0].bbox == (10.0, 20.0, 50.0, 60.0)


def test_supervision_mask_resized_and_low_conf_dropped():
    small = np.ones((60, 80), bool)
    dets = detections_from_supervision(sv_result([small, small], conf=(0.9, 0.3), cid=(1, 7)), (120, 160, 3), 0.6,
                                       lambda i: NAMES[i])
    assert [d.class_name for d in dets] == ['OREO_original'] and dets[0].mask.shape == (120, 160)


def test_no_mask_means_no_detection():
    r = types.SimpleNamespace(xyxy=np.zeros((0, 4)), confidence=np.zeros(0), class_id=np.zeros(0), mask=None)
    assert detections_from_supervision(r, (10, 10, 3), 0.5, str) == []


def test_detect_uses_model_detect_when_present():
    class M:
        def detect(self, color, conf):
            return ['ok', conf]
    assert detect(M(), np.zeros((4, 4, 3), np.uint8), 0.6) == ['ok', 0.6]


def test_load_model_missing_file(tmp_path):
    with pytest.raises(VisionError) as e:
        load_model(str(tmp_path / 'none.pth'))
    assert '모델 파일 없음' in str(e.value)


def test_pth_goes_to_rfdetr(tmp_path, monkeypatch):
    """.pth 는 ultralytics 가 아니라 RF-DETR 로 (rfdetr 가 없으면 설치 안내)."""
    import builtins
    f = tmp_path / 'checkpoint_best_total.pth'
    f.write_bytes(b'x')
    real_import = builtins.__import__

    def no_rfdetr(name, *a, **k):
        if name == 'rfdetr':
            raise ImportError('no rfdetr')
        return real_import(name, *a, **k)
    monkeypatch.setattr(builtins, '__import__', no_rfdetr)
    with pytest.raises(VisionError) as e:
        load_model(str(f))
    assert 'rfdetr' in str(e.value)
